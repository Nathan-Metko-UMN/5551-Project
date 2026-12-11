#include "ik_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

#include <kdl/chaindynparam.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>
namespace Controller
{
bool IkSolver::init(
    const std::string &urdf,
    const std::string &base,
    const std::string &tip,
    std::string &error)
{
    KDL::Tree tree;
    if (!kdl_parser::treeFromString(urdf, tree))
    {
        error = "Failed to parse the robot description into a KDL tree";
        return false;
    }
    KDL::Chain chain;
    if (!tree.getChain(base, tip, chain))
    {
        error = "No KDL chain from '" + base + "' to '" + tip + "'";
        return false;
    }

    if (!init(chain, error)) return false;  // sizes joint_limits_ as unlimited

    urdf::Model model;
    if (!model.initString(urdf))
    {
        error = "urdf::Model failed to parse";
        return false;
    }
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
        JointLimits &lim = joint_limits_[i];

        const auto j = model.getJoint(joint_names_[i]);
        if (!j || !j->limits) continue;  // no <limit> tag -> unlimited

        if (j->limits->velocity > 0.0) lim.vel_max = j->limits->velocity;
        if (j->limits->effort > 0.0) lim.effort = j->limits->effort;

        // continuous joints parse a <limit> too (for velocity), but their lower/upper are
        // meaningless
        if (j->type == urdf::Joint::REVOLUTE || j->type == urdf::Joint::PRISMATIC)
        {
            lim.pos_min = j->limits->lower;
            lim.pos_max = j->limits->upper;
        }
    }

    // Worst-case acceleration limits (URDF has none): a = (effort - gravity) / inertia.
    // Both terms depend on the pose, so sample poses across the joint ranges and keep,
    // per joint, the largest inertia it sees (diagonal of M(q)) and the largest gravity
    // load it must hold. Those two worst cases are combined even if they never happen
    // together, so the result is conservative.
    constexpr int kSamples = 3000;
    constexpr double kSafety = 0.8;     // M_ii ignores coupling between joints
    constexpr double kMinUsable = 0.1;  // keep >= 10% of effort even if gravity eats it all
    const unsigned int n = chain_.getNrOfJoints();

    KDL::ChainDynParam dyn(chain_, KDL::Vector(0.0, 0.0, -9.81));
    KDL::JntArray qs(n), grav(n);
    KDL::JntSpaceInertiaMatrix M(static_cast<int>(n));
    std::mt19937 rng(42);  // fixed seed: same limits every launch
    std::uniform_real_distribution<double> u01(0.0, 1.0);

    for (int k = 0; k < kSamples; ++k)
    {
        for (unsigned int i = 0; i < n; ++i)
        {
            const JointLimits &lim = joint_limits_[i];
            // continuous joints: one full turn covers every pose
            const double lo = std::isfinite(lim.pos_min) ? lim.pos_min : -M_PI;
            const double hi = std::isfinite(lim.pos_max) ? lim.pos_max : M_PI;
            qs(i) = lo + (hi - lo) * u01(rng);
        }
        if (dyn.JntToMass(qs, M) < 0 || dyn.JntToGravity(qs, grav) < 0)
        {
            error = "KDL dynamics failed while estimating acceleration limits";
            return false;
        }
        for (unsigned int i = 0; i < n; ++i)
        {
            joint_limits_[i].inertia_max = std::max(joint_limits_[i].inertia_max, M(i, i));
            joint_limits_[i].gravity_max =
                std::max(joint_limits_[i].gravity_max, std::abs(grav(i)));
        }
    }

    for (JointLimits &lim : joint_limits_)
    {
        if (!std::isfinite(lim.effort) || !(lim.inertia_max > 0.0)) continue;  // stays unlimited
        const double usable = std::max(lim.effort - lim.gravity_max, kMinUsable * lim.effort);
        lim.acel_max = kSafety * usable / lim.inertia_max;
    }
    return true;
}

void IkSolver::clampPositions(KDL::JntArray &q) const
{
    for (unsigned int i = 0; i < q.rows() && i < joint_limits_.size(); ++i)
    {
        q(i) = std::clamp(q(i), joint_limits_[i].pos_min, joint_limits_[i].pos_max);
    }
}

bool IkSolver::init(const KDL::Chain &chain, std::string &error)
{
    // Solvers hold a reference to chain_, so drop them before replacing it.
    fk_.reset();
    jac_.reset();
    joint_names_.clear();

    chain_ = chain;
    if (chain_.getNrOfJoints() == 0)
    {
        error = "KDL chain has no movable joints";
        return false;
    }

    for (unsigned int i = 0; i < chain_.getNrOfSegments(); ++i)
    {
        const KDL::Joint &joint = chain_.getSegment(i).getJoint();
        if (joint.getType() != KDL::Joint::Fixed) joint_names_.push_back(joint.getName());
    }

    fk_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);

    const unsigned int n = chain_.getNrOfJoints();
    J_.resize(n);
    Jt_.resize(6, n);
    WinvJt_.resize(n, 6);
    dq0_.resize(n);
    w_eff_.resize(n);
    qsat_.resize(n);
    qdot_prev_ = Eigen::VectorXd::Zero(n);

    // Unlimited until init(urdf, ...) fills in real values.
    joint_limits_.assign(n, JointLimits{});
    extra_grad_ = Eigen::VectorXd::Zero(n);

    return setSettings(IkSettings{}, error);
}

bool IkSolver::setSettings(const IkSettings &settings, std::string &error)
{
    const auto n = static_cast<Eigen::Index>(chain_.getNrOfJoints());
    IkSettings s = settings;
    if (s.joint_weights.size() == 0) s.joint_weights = Eigen::VectorXd::Ones(n);
    if (s.rest_posture.size() == 0) s.rest_posture = Eigen::VectorXd::Zero(n);
    if (s.null_space_mask.size() == 0) s.null_space_mask = Eigen::VectorXd::Ones(n);

    if (s.joint_weights.size() != n || s.rest_posture.size() != n || s.null_space_mask.size() != n)
    {
        error = "joint_weights, rest_posture and null_space_mask need one entry per joint (" +
                std::to_string(n) + ")";
        return false;
    }
    if ((s.joint_weights.array() <= 0.0).any())
    {
        error = "joint_weights must all be positive";
        return false;
    }
    if (!(s.velocity_memory >= 0.0 && s.velocity_memory < 1.0))
    {
        error = "velocity_memory must be in [0, 1)";
        return false;
    }
    settings_ = s;
    w_inv_ = settings_.joint_weights.cwiseInverse();
    return true;
}

bool IkSolver::velocityIk(
    const KDL::JntArray &q,
    const KDL::Twist &v,
    KDL::JntArray &qdot,
    double dt)
{
    const unsigned int n = chain_.getNrOfJoints();
    if (!jac_ || q.rows() != n) return false;
    if (qdot.rows() != n) qdot.resize(n);  // allocates only the first time

    // 1. Jacobian at q (world frame, reference point = tip origin).
    if (jac_->JntToJac(q, J_) < 0) return false;

    // 2. Express the task along the task-frame axes (rows of S = task axes), then
    //    apply task weights. A weight of 0 drops that direction, e.g. spin about the wire.
    Eigen::Matrix<double, 6, 6> S = Eigen::Matrix<double, 6, 6>::Zero();
    S.topLeftCorner<3, 3>() = task_R_.transpose();
    S.bottomRightCorner<3, 3>() = task_R_.transpose();
    S = settings_.task_weights.asDiagonal() * S;

    Eigen::Matrix<double, 6, 1> v6;
    for (int i = 0; i < 6; ++i) v6(i) = v(i);
    const Eigen::Matrix<double, 6, 1> vt = S * v6;
    Jt_.noalias() = S * J_.data;

    // 3. Joint limits (SNS-style): solve, clamp every joint whose velocity is outside
    //    its box to that bound, take its contribution out of the task, and re-solve the
    //    rest with the remaining joints. The box is [minVelo, maxVelo] (position, velocity,
    //    braking) intersected with what acel_max allows this tick: last command +- a*dt.
    // A zero period (can happen on the first tick) would give 0/0 in the bounds.
    if (!(dt > 0.0)) dt = 1e-3;
    if (qdot_prev_.size() != static_cast<Eigen::Index>(n)) qdot_prev_ = Eigen::VectorXd::Zero(n);

    // Allowed final command for joint i this tick.
    auto box = [&](unsigned int i, double &lo, double &hi)
    {
        const JointLimits &lim = joint_limits_[i];
        double vlo = lim.minVelo(q(i), dt);
        double vhi = lim.maxVelo(q(i), dt);
        if (vlo > vhi) vlo = vhi;  // joint is already outside its range
        const double step = lim.acel_max * dt;
        const double alo = qdot_prev_(i) - step, ahi = qdot_prev_(i) + step;
        lo = std::max(vlo, alo);
        hi = std::min(vhi, ahi);
        if (lo > hi)  // last command is outside the velocity box: get back as fast as allowed
            lo = hi = (ahi < vlo) ? ahi : alo;
    };

    w_eff_ = w_inv_;  // every joint free to start
    qsat_.setZero();  // velocities of the clamped joints

    // Counter-rotation (see setCounterRotation): the driven joint is left out of the IK
    // and only does the spin; the counter joint's IK part gets bounds shifted by the spin.
    double spin = 0.0;
    const bool spinning = spin_rate_ != 0.0;
    if (spinning)
    {
        double lo, hi;
        box(spin_driven_, lo, hi);
        spin = std::clamp(spin_rate_, lo, hi);
        w_eff_(spin_driven_) = 0.0;  // qsat_ stays 0: the IK part of the driven joint is 0
    }

    spin_now_ = spin;

    for (unsigned int pass = 0; pass <= n; ++pass)
    {
        // The free joints only have to produce what the clamped ones don't
        const Eigen::Matrix<double, 6, 1> vt_rem = vt - Jt_ * qsat_;
        solveWeighted(q, vt_rem, qdot);  // clamped joints come out 0 (w_eff_ = 0)
        qdot.data += qsat_;

        bool clamped_new = false;
        for (unsigned int i = 0; i < n; ++i)
        {
            if (w_eff_(i) == 0.0) continue;
            double lo, hi;
            box(i, lo, hi);
            if (spinning && i == spin_counter_)
            {
                // final command = IK part - spin must stay in [lo, hi]
                lo += spin;
                hi += spin;
            }
            if (qdot(i) < lo || qdot(i) > hi)
            {
                qsat_(i) = std::clamp(qdot(i), lo, hi);
                w_eff_(i) = 0.0;
                clamped_new = true;
            }
        }
        if (!clamped_new) break;
    }
    if (spinning)
    {
        qdot(spin_driven_) = spin;
        qdot(spin_counter_) -= spin;
    }
    if (!qdot.data.allFinite()) return false;
    qdot_prev_ = qdot.data;  // same size: no allocation
    return true;
}

// Steps 4-6 of velocityIk() with the current effective inverse weights w_eff_.
void IkSolver::solveWeighted(
    const KDL::JntArray &q,
    const Eigen::Matrix<double, 6, 1> &vt,
    KDL::JntArray &qdot)
{
    // 4. A = J W^-1 J^T (6x6). One eigen-decomposition gives both the damped
    //    inverse (main step) and the plain pseudo-inverse (null-space projector).
    WinvJt_.noalias() = w_eff_.asDiagonal() * Jt_.transpose();
    Eigen::Matrix<double, 6, 6> A;
    A.noalias() = Jt_ * WinvJt_;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(A);
    const Eigen::Matrix<double, 6, 1> &ev = eig.eigenvalues();  // ascending, = sigma^2
    const Eigen::Matrix<double, 6, 6> &V = eig.eigenvectors();

    // Eigenvalues ~0 are directions the task doesn't use (zero task weights)
    // or exact singularities; give them no motion.
    constexpr double kZero = 1e-12;
    sigma_min_ = 0.0;
    for (int i = 0; i < 6; ++i)
    {
        if (ev(i) > kZero)
        {
            sigma_min_ = std::sqrt(ev(i));
            break;
        }
    }

    // Damping ramps in smoothly only near a singularity, so steps are exact elsewhere.
    double lambda2 = 0.0;
    if (sigma_min_ < settings_.damping_threshold)
    {
        const double r = sigma_min_ / settings_.damping_threshold;
        lambda2 = settings_.max_damping * settings_.max_damping * (1.0 - r * r);
    }

    Eigen::Matrix<double, 6, 1> damped_inv, pinv;
    for (int i = 0; i < 6; ++i)
    {
        const bool used = ev(i) > kZero;
        damped_inv(i) = used ? 1.0 / (ev(i) + lambda2) : 0.0;
        pinv(i) = used ? 1.0 / ev(i) : 0.0;
    }

    // 5. Primary task: qdot = W^-1 J^T (A + lambda^2 I)^-1 v
    const Eigen::Matrix<double, 6, 1> y = V * damped_inv.asDiagonal() * V.transpose() * vt;
    qdot.data.noalias() = WinvJt_ * y;

    // 6. Secondary task in the null space: dq0 - J#(J dq0), with J# = W^-1 J^T A^+.
    //    Moving along this doesn't change the tip (to first order). Locked joints
    //    have w_eff_ = 0, so the secondary terms leave them alone too.
    //    dq0 = -W^-1 (k M (q - rest) + extra_grad), i.e. gradient descent on
    //    the rest-posture cost plus any caller-supplied cost (e.g. wire keep-out).
    const bool has_extra = !extra_grad_.isZero(0.0);
    const bool has_memory = settings_.velocity_memory > 0.0;
    if (settings_.null_space_gain > 0.0 || has_extra || has_memory)
    {
        dq0_ = -settings_.null_space_gain *
               w_eff_.cwiseProduct(settings_.null_space_mask)
                   .cwiseProduct(q.data - settings_.rest_posture);  // -k M W^-1 grad(H)
        if (has_extra) dq0_.noalias() -= w_eff_.cwiseProduct(extra_grad_);
        if (has_memory)
        {
            // Prefer each free joint's previous velocity: qdot = r + J#(v - J r) with
            // r = memory * qdot_prev, i.e. the smallest weighted change that does the task.
            for (Eigen::Index i = 0; i < dq0_.size(); ++i)
            {
                if (w_eff_(i) == 0.0) continue;  // locked or driven: not the IK's to choose
                double r = qdot_prev_(i);
                // The counter joint's command also holds -spin; its IK part is what we keep.
                if (spin_rate_ != 0.0 && static_cast<unsigned int>(i) == spin_counter_)
                    r += spin_now_;
                dq0_(i) += settings_.velocity_memory * r;
            }
        }
        const Eigen::Matrix<double, 6, 1> Jdq0 = Jt_ * dq0_;
        const Eigen::Matrix<double, 6, 1> z = V * pinv.asDiagonal() * V.transpose() * Jdq0;
        qdot.data.noalias() += dq0_;
        qdot.data.noalias() -= WinvJt_ * z;
    }
}

bool IkSolver::setAccelLimits(const Eigen::VectorXd &accel)
{
    if (accel.size() != static_cast<Eigen::Index>(joint_limits_.size())) return false;
    for (size_t i = 0; i < joint_limits_.size(); ++i)
    {
        const double a = accel(static_cast<Eigen::Index>(i));
        if (a > 0.0) joint_limits_[i].acel_max = a;
    }
    return true;
}

void IkSolver::resetVelocity()
{
    qdot_prev_ = Eigen::VectorXd::Zero(chain_.getNrOfJoints());
}

bool IkSolver::setCounterRotation(unsigned int driven, unsigned int counter, double rate)
{
    const unsigned int n = chain_.getNrOfJoints();
    if (driven >= n || counter >= n || driven == counter) return false;
    spin_driven_ = driven;
    spin_counter_ = counter;
    spin_rate_ = rate;
    return true;
}

bool IkSolver::setSecondaryGradient(const Eigen::VectorXd &grad)
{
    if (grad.size() != extra_grad_.size()) return false;
    extra_grad_ = grad;  // same size: no allocation
    return true;
}

bool IkSolver::fk(const KDL::JntArray &q, KDL::Frame &pose) const
{
    return fk_ && fk_->JntToCart(q, pose) >= 0;
}

bool IkSolver::jacobian(const KDL::JntArray &q, KDL::Jacobian &J) const
{
    return jac_ && jac_->JntToJac(q, J) >= 0;
}

}  // namespace Controller