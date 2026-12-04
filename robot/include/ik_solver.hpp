#ifndef IK_SOLVER_HPP_
#define IK_SOLVER_HPP_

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

    /** Build the chain base -> tip from URDF text. On failure returns false and sets error. */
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
    bool velocityIk(const KDL::JntArray &q, const KDL::Twist &v, KDL::JntArray &qdot);

    /** Smallest singular value of the weighted task Jacobian from the last velocityIk(). */
    double lastSigmaMin() const { return sigma_min_; }

private:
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
};

}  // namespace Controller

#endif  // IK_SOLVER_HPP_