#ifndef IK_SOLVER_HPP_
#define IK_SOLVER_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>

namespace Controller
{
/** Tuning for velocityIk(). Vectors left empty get defaults sized to the chain. */
struct IkSettings
{
    Eigen::VectorXd joint_weights;  ///< n; larger = joint moves less. Empty = all 1.
    Eigen::Matrix<double, 6, 1> task_weights =
        Eigen::Matrix<double, 6, 1>::Ones();  ///< vx vy vz wx wy wz
    double max_damping = 0.02;                ///< lambda used at a singularity
    double damping_threshold = 0.05;          ///< sigma_min below which damping ramps in
    double null_space_gain = 0.0;             ///< k for the rest-posture term; 0 = off
    Eigen::VectorXd rest_posture;             ///< n; empty = all 0
    Eigen::VectorXd
        null_space_mask;  ///< n; 0 = no rest-posture pull on that joint, 1 = full. Empty = all 1.
};

/**
 * Limits of one joint, plus the box constraint on its velocity command for one
 * control period (Flacco et al., SNS): the joint can still stop before its position
 * limit with acceleration acel_max, and qdot = 0 is always allowed inside the range.
 */
struct JointLimits
{
    static constexpr double kInf = std::numeric_limits<double>::infinity();

    double pos_min = -kInf, pos_max = kInf;  // +-inf for continuous joints
    double vel_max = kInf;
    double acel_max = kInf;

    // Where acel_max came from (worst case over sampled poses), for logging.
    double effort = kInf;       // URDF <limit effort>
    double gravity_max = 0.0;   // largest gravity torque/force the joint must hold
    double inertia_max = 0.0;   // largest inertia the joint sees (diagonal of M(q))

    double maxVelo(double qh, double dt) const
    {
        return std::min(
            {(pos_max - qh) / dt,
             vel_max,
             std::sqrt(2.0 * acel_max * std::max(pos_max - qh, 0.0))});
    }

    double minVelo(double qh, double dt) const
    {
        return std::max(
            {(pos_min - qh) / dt,
             -vel_max,
             -std::sqrt(2.0 * acel_max * std::max(qh - pos_min, 0.0))});
    }
};

/**
 * Kinematics and IK for one KDL chain.
 **/
class IkSolver
{
public:
    IkSolver() = default;
    IkSolver(const IkSolver &) = delete;
    IkSolver &operator=(const IkSolver &) = delete;
    IkSolver(IkSolver &&) = delete;
    IkSolver &operator=(IkSolver &&) = delete;

    /**
     * Build the chain base -> tip from URDF text. On failure returns false and sets error.
     * Also reads position/velocity limits and estimates worst-case acceleration limits
     * from the URDF efforts and link inertias.
     */
    bool init(
        const std::string &urdf,
        const std::string &base,
        const std::string &tip,
        std::string &error);

    /** Use an existing chain, e.g. one built by hand in a test. */
    bool init(const KDL::Chain &chain, std::string &error);

    bool initialized() const { return fk_ != nullptr; }
    unsigned int numJoints() const { return chain_.getNrOfJoints(); }

    /** Movable joints in chain order (base to tip). q vectors use this order. */
    const std::vector<std::string> &jointNames() const { return joint_names_; }

    /** Pose of the tip in the base frame. False on a KDL error (e.g. wrong q size). */
    bool fk(const KDL::JntArray &q, KDL::Frame &pose) const;

    /** 6 x n Jacobian of the tip origin, expressed in the base frame (rows vx vy vz wx wy wz). */
    bool jacobian(const KDL::JntArray &q, KDL::Jacobian &J) const;

    /** Check sizes and store. Call after init(). */
    bool setSettings(const IkSettings &settings, std::string &error);

    /**
     * Joint velocities that produce twist v (world frame, rows vx vy vz wx wy wz):
     * weighted damped least squares plus a null-space pull toward rest_posture.
     * No allocation once qdot has the right size.
     */
    bool velocityIk(const KDL::JntArray &q, const KDL::Twist &v, KDL::JntArray &qdot, double dt);

    /** Limits per joint, in chain order. */
    const std::vector<JointLimits> &jointLimits() const { return joint_limits_; }

    /** Clamp joint positions into their position limits (anti-windup for position commands). */
    void clampPositions(KDL::JntArray &q) const;

    /** Smallest singular value of the weighted task Jacobian from the last velocityIk(). */
    double lastSigmaMin() const { return sigma_min_; }

    /**
     * Axes that task_weights apply to: columns = task x, y, z expressed in world.
     * Default = world axes. E.g. pass the wire frame (z = tangent) and set the last
     * task weight to 0 to leave spin about the wire free.
     */
    void setTaskFrame(const Eigen::Matrix3d &R) { task_R_ = R; }

private:
    Eigen::Matrix3d task_R_ = Eigen::Matrix3d::Identity();
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
    std::vector<std::string> joint_names_;

    IkSettings settings_;
    Eigen::VectorXd w_inv_;  // 1 / joint_weights

    // Scratch buffers, sized in init() so velocityIk() never allocates.
    KDL::Jacobian J_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> Jt_;  // task-weighted J
    Eigen::MatrixXd WinvJt_;                       // n x 6
    Eigen::VectorXd dq0_;                          // secondary-task step
    double sigma_min_ = 0.0;

    void solveWeighted(
        const KDL::JntArray &q,
        const Eigen::Matrix<double, 6, 1> &vt,
        KDL::JntArray &qdot);

    std::vector<JointLimits> joint_limits_;
    Eigen::VectorXd qsat_;   // velocities of joints clamped at a bound
    Eigen::VectorXd w_eff_;  // w_inv_ with locked joints set to 0
};

}  // namespace Controller

#endif  // IK_SOLVER_HPP_