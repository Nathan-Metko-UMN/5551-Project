#include "ik_solver.hpp"

#include <cmath>

#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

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
    return init(chain, error);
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
    return setSettings(IkSettings{}, error);
}

bool IkSolver::setSettings(const IkSettings &settings, std::string &error)
{
    const auto n = static_cast<Eigen::Index>(chain_.getNrOfJoints());
    IkSettings s = settings;
    if (s.joint_weights.size() == 0) s.joint_weights = Eigen::VectorXd::Ones(n);
    if (s.rest_posture.size() == 0) s.rest_posture = Eigen::VectorXd::Zero(n);

    if (s.joint_weights.size() != n || s.rest_posture.size() != n)
    {
        error =
            "joint_weights and rest_posture need one entry per joint (" + std::to_string(n) + ")";
        return false;
    }
    if ((s.joint_weights.array() <= 0.0).any())
    {
        error = "joint_weights must all be positive";
        return false;
    }
    settings_ = s;
    w_inv_ = settings_.joint_weights.cwiseInverse();
    return true;
}

bool IkSolver::velocityIk(const KDL::JntArray &q, const KDL::Twist &v, KDL::JntArray &qdot)
{
    const unsigned int n = chain_.getNrOfJoints();
    if (!jac_ || q.rows() != n) return false;
    if (qdot.rows() != n) qdot.resize(n);  // allocates only the first time

    // 1. Jacobian at q (world frame, reference point = tip origin).
    if (jac_->JntToJac(q, J_) < 0) return false;

    // 2. Task weights: scale rows of J and of v. A weight of 0 drops that direction.
    Eigen::Matrix<double, 6, 1> vt;
    for (int i = 0; i < 6; ++i) vt(i) = settings_.task_weights(i) * v(i);
    Jt_.noalias() = settings_.task_weights.asDiagonal() * J_.data;

    // 3. A = J W^-1 J^T (6x6). One eigen-decomposition gives both the damped
    //    inverse (main step) and the plain pseudo-inverse (null-space projector).
    WinvJt_.noalias() = w_inv_.asDiagonal() * Jt_.transpose();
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

    // 4. Primary task: qdot = W^-1 J^T (A + lambda^2 I)^-1 v
    const Eigen::Matrix<double, 6, 1> y = V * damped_inv.asDiagonal() * V.transpose() * vt;
    qdot.data.noalias() = WinvJt_ * y;

    // 5. Secondary task in the null space: dq0 - J#(J dq0), with J# = W^-1 J^T A^+.
    //    Moving along this doesn't change the tip (to first order).
    if (settings_.null_space_gain > 0.0)
    {
        dq0_ = -settings_.null_space_gain *
               w_inv_.cwiseProduct(q.data - settings_.rest_posture);  // -k W^-1 grad(H)
        const Eigen::Matrix<double, 6, 1> Jdq0 = Jt_ * dq0_;
        const Eigen::Matrix<double, 6, 1> z = V * pinv.asDiagonal() * V.transpose() * Jdq0;
        qdot.data.noalias() += dq0_;
        qdot.data.noalias() -= WinvJt_ * z;
    }
    return qdot.data.allFinite();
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