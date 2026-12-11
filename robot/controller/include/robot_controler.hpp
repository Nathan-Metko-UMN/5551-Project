// Copyright 2023 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ROBOT_CONTROLER_HPP_
#define ROBOT_CONTROLER_HPP_

#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <kdl/frames.hpp>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"

#include "bspline.hpp"
#include "ik_solver.hpp"

namespace Controller
{
class RobotController : public controller_interface::ControllerInterface
{
public:
    RobotController();

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update(
        const rclcpp::Time &time,
        const rclcpp::Duration &period) override;

    controller_interface::CallbackReturn on_init() override;

    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State &previous_state) override;

    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &previous_state) override;

    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &previous_state) override;

protected:
    std::vector<std::string> joint_names_;
    std::vector<std::string> command_interface_types_;
    std::vector<std::string> state_interface_types_;

    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
        joint_position_command_interface_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
        joint_velocity_command_interface_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
        joint_position_state_interface_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>>
        joint_velocity_state_interface_;

    std::unordered_map<
        std::string,
        std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> *>
        command_interface_map_ = {
            {"position", &joint_position_command_interface_},
            {"velocity", &joint_velocity_command_interface_}};

    std::unordered_map<
        std::string,
        std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> *>
        state_interface_map_ = {
            {"position", &joint_position_state_interface_},
            {"velocity", &joint_velocity_state_interface_}};

    std::optional<wire::Wire> wire_;

    bool started_ = false;
    IkSolver ik_;
    double s_ = 0;

    KDL::JntArray q_;      // measured joint positions
    KDL::JntArray q_cmd_;  // desired joint positions
    KDL::JntArray qdot_;   // velo
    KDL::Frame ee_pose_;   // FK result: end-effector pose in world

    int dir_ = 1;         // +1 forward, -1 backward
    double v_ = 0.0;      // current speed along the wire (>= 0)
    double v_max_ = 0.3;  // m/s
    double a_max_ = 0.2;  // m/s^2
    double K = 1;

    // ---- Wire keep-out field for the chassis ----
    // A sphere of radius keepout_radius_ sits on every wire sample. Where a sphere
    // reaches the chassis point (base center at height keepout_ground_z_), it adds
    // 0.5 * gain * (radius - distance)^2 * ds to the cost. The cost is summed over the
    // whole wire and reduced in the IK null space by moving base_x / base_y.
    std::vector<Eigen::Vector3d> wire_pts_;  // wire samples, ~1 cm apart
    double wire_ds_ = 0.01;                  // m of wire per sample (weights each sphere)
    double keepout_radius_ = 0.6;            // m, sphere radius around each wire point
    double keepout_gain_ = 10.0;             // stiffness per meter of wire inside the radius
    double keepout_ground_z_ = 0.0;          // m, height of the chassis point tested
    double keepout_cost_ = 0.0;              // last total cost (for logging)
    double keepout_dmin_ = 0.0;              // last distance to the nearest wire point
    Eigen::VectorXd field_grad_;             // joint-space gradient handed to the IK

    // ---- Chassis spin under a still arm ----
    // base_theta turns at base_spin_rate_ while yaw turns back by the same amount
    // (IkSolver::setCounterRotation). Ramped at base_spin_accel_ so yaw can keep up.
    double base_spin_rate_ = 0.0;   // rad/s target, 0 = off
    double base_spin_accel_ = 1.0;  // rad/s^2 ramp
    double base_spin_ = 0.0;        // current (ramped) rate

    /** Sum the sphere penalties at chassis point (x, y); returns the cost, xy gradient out. */
    double keepoutField(double x, double y, Eigen::Vector2d &grad_xy);

    KDL::Frame toKdl(const Eigen::Isometry3d &T)
    {
        const Eigen::Matrix3d &R = T.linear();
        const Eigen::Vector3d &p = T.translation();
        return KDL::Frame(
            KDL::Rotation(
                R(0, 0),
                R(0, 1),
                R(0, 2),
                R(1, 0),
                R(1, 1),
                R(1, 2),
                R(2, 0),
                R(2, 1),
                R(2, 2)),
            KDL::Vector(p.x(), p.y(), p.z()));
    }
};

}  // namespace Controller

#endif  // ROBOT_CONTROLER_HPP_