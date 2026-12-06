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

#include <stddef.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "robot_controler.hpp"
#include "wire_config.hpp"

using config_type = controller_interface::interface_configuration_type;

namespace Controller
{
RobotController::RobotController() : controller_interface::ControllerInterface() {}

controller_interface::CallbackReturn RobotController::on_init()
{
    // should have error handling
    joint_names_ = auto_declare<std::vector<std::string>>("joints", joint_names_);
    command_interface_types_ =
        auto_declare<std::vector<std::string>>("command_interfaces", command_interface_types_);
    state_interface_types_ =
        auto_declare<std::vector<std::string>>("state_interfaces", state_interface_types_);

    return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration RobotController::command_interface_configuration()
    const
{
    controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

    conf.names.reserve(joint_names_.size() * command_interface_types_.size());
    for (const auto &joint_name : joint_names_)
    {
        for (const auto &interface_type : command_interface_types_)
        {
            conf.names.push_back(joint_name + "/" + interface_type);
        }
    }

    return conf;
}

controller_interface::InterfaceConfiguration RobotController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration conf = {config_type::INDIVIDUAL, {}};

    conf.names.reserve(joint_names_.size() * state_interface_types_.size());
    for (const auto &joint_name : joint_names_)
    {
        for (const auto &interface_type : state_interface_types_)
        {
            conf.names.push_back(joint_name + "/" + interface_type);
        }
    }

    return conf;
}

controller_interface::CallbackReturn RobotController::on_configure(const rclcpp_lifecycle::State &)
{
    std::string error;
    if (!ik_.init(get_robot_description(), "world", "end_effector_pose", error))
    {
        RCLCPP_ERROR(get_node()->get_logger(), "Error building ik, %s", error.c_str());
        return CallbackReturn::ERROR;
    }

    if (ik_.jointNames() != joint_names_)
    {
        RCLCPP_ERROR(get_node()->get_logger(), "Joint names differ in IK setup");
        return CallbackReturn::ERROR;
    }

    // Show the limits the IK will enforce (acceleration is a worst-case estimate)
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
        const JointLimits &lim = ik_.jointLimits()[i];
        RCLCPP_INFO(
            get_node()->get_logger(),
            "limits %-14s pos [%+.3f, %+.3f]  vel %6.2f  acc %8.2f  "
            "(effort %6.1f, max gravity %6.2f, max inertia %.4f)",
            joint_names_[i].c_str(),
            lim.pos_min,
            lim.pos_max,
            lim.vel_max,
            lim.acel_max,
            lim.effort,
            lim.gravity_max,
            lim.inertia_max);
    }

    IkSettings settings;
    // Weights are along the wire frame set each tick in update() (z = tangent):
    //                     px py pz  rx ry  spin-about-wire (free: it's a ring)
    settings.task_weights << 1, 1, 1, 1, 1, 0;
    settings.joint_weights.resize(ik_.numJoints());
    // joints are            x  y    Byaw Ayaw sh el ft wp wy
    settings.joint_weights << 10, 10, 100000, 3, 1, 3, 3, 1, 1;
    settings.rest_posture.resize(ik_.numJoints());
    // comfortable arm pose, away from limits (shoulder upper limit is 0.415)
    //                       x  y bth yaw sh   el   ft   wp   wy
    settings.rest_posture << 0, 0, 0, 0, -1.1, 0.0, 0.0, 1.0, -0.7;

    settings.null_space_mask.resize(ik_.numJoints());
    //                          x y bth yaw sh el ft wp wy
    settings.null_space_mask << 0, 0, 0, 0, 1, 0, 0, 0, 0;

    settings.null_space_gain = 10.0;

    if (!ik_.setSettings(settings, error))
    {
        return CallbackReturn::ERROR;
    }

    q_.resize(ik_.numJoints());
    qdot_.resize(ik_.numJoints());

    try
    {
        wire_.emplace(wire::loadWire(*get_node()));  // same function + params as wire_generator
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to build wire: %s", e.what());
        return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_node()->get_logger(), "Wire loaded, length %.3f m", wire_->length());

    return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RobotController::on_activate(const rclcpp_lifecycle::State &)
{
    // clear out vectors in case of restart
    joint_position_command_interface_.clear();
    joint_velocity_command_interface_.clear();
    joint_position_state_interface_.clear();
    joint_velocity_state_interface_.clear();

    // assign command interfaces
    for (auto &interface : command_interfaces_)
    {
        command_interface_map_[interface.get_interface_name()]->push_back(interface);
    }

    // assign state interfaces
    for (auto &interface : state_interfaces_)
    {
        state_interface_map_[interface.get_interface_name()]->push_back(interface);
    }

    started_ = false;
    return CallbackReturn::SUCCESS;
}

controller_interface::return_type RobotController::update(
    const rclcpp::Time &time,
    const rclcpp::Duration &period)
{
    // get ee_pose from ik_solver fk
    for (size_t i = 0; i < joint_position_state_interface_.size(); i++)
    {
        std::optional<double> joint_position =
            joint_position_state_interface_[i].get().get_optional();
        if (!joint_position.has_value())
        {
            return controller_interface::return_type::OK;
        }

        q_(static_cast<unsigned int>(i)) = joint_position.value();
    }

    if (!ik_.fk(q_, ee_pose_))
    {
        return controller_interface::return_type::ERROR;
    }

    if (!started_)
    {
        s_ = wire_->project(Eigen::Vector3d(ee_pose_.p.x(), ee_pose_.p.y(), ee_pose_.p.z()));
        started_ = true;
        dir_ = 1;
        v_ = 0.0;
        return controller_interface::return_type::OK;
    }

    const double L = wire_->length();
    const double dt = period.seconds();

    // distance left in the direction we're heading
    const double dist = (dir_ > 0) ? L - s_ : s_;

    // speed-up at a_max_, cap at v_max_, and slow down early enough to stop at the end
    v_ = std::min({v_ + a_max_ * dt, v_max_, std::sqrt(2.0 * a_max_ * std::max(dist, 0.0))});
    s_ += dir_ * v_ * dt;

    if (s_ >= L || s_ <= 0.0 || dist < 1e-4)  // reached an end -> stop and turn around
    {
        s_ = std::clamp(s_, 0.0, L);
        dir_ = -dir_;
        v_ = 0.0;
        RCLCPP_INFO(get_node()->get_logger(), "[DBG] TURNAROUND at s=%.3f, now dir=%+d", s_, dir_);
    }
    const double v_signed = dir_ * v_;

    const Eigen::Vector3d p = wire_->position(s_);
    const Eigen::Vector3d t = wire_->tangent(s_);
    const KDL::Vector z_t = KDL::Vector(t.x(), t.y(), t.z());
    KDL::Vector x_t = ee_pose_.M.UnitX();  // current tip x
    x_t = x_t - KDL::dot(x_t, z_t) * z_t;  // remove the part along the wire
    if (x_t.Norm() < 1e-6) x_t = ee_pose_.M.UnitY() - KDL::dot(ee_pose_.M.UnitY(), z_t) * z_t;
    x_t.Normalize();
    const KDL::Vector y_t = z_t * x_t;  // KDL '*' on Vectors = cross product

    KDL::Frame target(KDL::Rotation(x_t, y_t, z_t), KDL::Vector(p.x(), p.y(), p.z()));

    KDL::Twist error = KDL::diff(ee_pose_, target);  // position part

    // Rotation error: smallest rotation taking the ring axis (tool z) onto the tangent.
    // Its axis is perpendicular to the tangent, so it never asks for spin about the wire.
    const KDL::Vector z_cur = ee_pose_.M.UnitZ();
    const KDL::Vector tilt_axis = z_cur * z_t;  // cross product
    const double sin_a = tilt_axis.Norm(), cos_a = KDL::dot(z_cur, z_t);
    error.rot =
        (sin_a > 1e-9) ? tilt_axis * (std::atan2(sin_a, cos_a) / sin_a) : KDL::Vector::Zero();
    const KDL::Twist raw_error = error;

    // Task weights act along this frame: spin about z_t (the wire) is weighted 0 = free.
    Eigen::Matrix3d R_task;
    R_task << x_t.x(), y_t.x(), z_t.x(), x_t.y(), y_t.y(), z_t.y(), x_t.z(), y_t.z(), z_t.z();
    ik_.setTaskFrame(R_task);

    if (error.vel.Norm() * K > 0.1)
    {
        error = error / (error.vel.Norm() * K / 0.1);
    }

    const KDL::Twist feedforward(KDL::Vector(t.x(), t.y(), t.z()) * v_signed, KDL::Vector::Zero());
    const KDL::Twist twist = K * error + feedforward;

    if (!ik_.velocityIk(q_, twist, qdot_, period.seconds()))
    {
        return controller_interface::return_type::ERROR;
    }

    // ---------------- DEBUG LOGGING ----------------
    const auto log = get_node()->get_logger();
    auto &clk = *get_node()->get_clock();

    // Tool axes (measured, from FK)
    const KDL::Vector kx = ee_pose_.M.UnitX(), kz = ee_pose_.M.UnitZ();
    const Eigen::Vector3d xt(kx.x(), kx.y(), kx.z()), zt(kz.x(), kz.y(), kz.z());

    // Ring spin about the wire, measured against the wire's own frame at s_.
    // This rotation is free now, so it is expected to wander.
    const Eigen::Vector3d xw = wire_->pose(s_).linear().col(0);
    const double spin_deg = std::atan2(xw.cross(xt).dot(t), xw.dot(xt)) * 180.0 / M_PI;
    const double z_align = zt.dot(t);  // +1 = tool z along +tangent, -1 = flipped

    // end_effector link pose (what Gazebo reports), from the fixed joint in robot.urdf
    static const KDL::Frame kEeOffset(
        KDL::Rotation::RPY(3.14159, -1.5708, 0.0),
        KDL::Vector(0.0175, 0.0, 0.226298));
    const KDL::Frame ee_link = ee_pose_ * kEeOffset.Inverse();

    RCLCPP_INFO_THROTTLE(
        log,
        clk,
        250,
        "[DBG] dir=%+d s=%.3f/%.3f v=%.3f | goal=(%.3f %.3f %.3f) fk=(%.3f %.3f %.3f) "
        "|perr|=%.4f |rerr|=%.4f | zdot=%+.3f spin=%+.1fdeg | ee_link=(%.3f %.3f %.3f) "
        "|qdot|=%.3f",
        dir_,
        s_,
        L,
        v_,
        p.x(),
        p.y(),
        p.z(),
        ee_pose_.p.x(),
        ee_pose_.p.y(),
        ee_pose_.p.z(),
        raw_error.vel.Norm(),
        raw_error.rot.Norm(),
        z_align,
        spin_deg,
        ee_link.p.x(),
        ee_link.p.y(),
        ee_link.p.z(),
        qdot_.data.norm());

    RCLCPP_INFO_THROTTLE(
        log,
        clk,
        250,
        "[DBG] q    = [x %+.3f y %+.3f bth %+.3f | yaw %+.3f sh %+.3f el %+.3f ft %+.3f wp "
        "%+.3f wy %+.3f]",
        q_(0),
        q_(1),
        q_(2),
        q_(3),
        q_(4),
        q_(5),
        q_(6),
        q_(7),
        q_(8));
    RCLCPP_INFO_THROTTLE(
        log,
        clk,
        250,
        "[DBG] qdot = [x %+.3f y %+.3f bth %+.3f | yaw %+.3f sh %+.3f el %+.3f ft %+.3f wp "
        "%+.3f wy %+.3f]",
        qdot_(0),
        qdot_(1),
        qdot_(2),
        qdot_(3),
        qdot_(4),
        qdot_(5),
        qdot_(6),
        qdot_(7),
        qdot_(8));

    for (size_t i = 0; i < joint_velocity_command_interface_.size(); ++i)
    {
        const double cmd = qdot_(static_cast<unsigned int>(i));
        if (!joint_velocity_command_interface_[i].get().set_value(cmd))
        {
            RCLCPP_WARN_THROTTLE(
                get_node()->get_logger(),
                *get_node()->get_clock(),
                1000,
                "Could not write position command for %s",
                joint_names_[i].c_str());
        }
    }

    RCLCPP_INFO_THROTTLE(
        get_node()->get_logger(),
        *get_node()->get_clock(),
        500,
        "Position error (rot): x:%.2f, y:%.2f, z:%.2f, (pose): x:%.2f, y:%.2f, z:%.2f",
        error.rot.x(),
        error.rot.y(),
        error.rot.z(),
        error.vel.x(),
        error.vel.y(),
        error.vel.z());

    RCLCPP_DEBUG_THROTTLE(
        get_node()->get_logger(),
        *get_node()->get_clock(),
        500,
        "Wire Pose: %.4f, Goal pose: x %.2f, y %.2f, z %.2f",
        s_,
        target.p.x(),
        target.p.y(),
        target.p.z());

    return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn RobotController::on_deactivate(const rclcpp_lifecycle::State &)
{
    return CallbackReturn::SUCCESS;
}

}  // namespace Controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(Controller::RobotController, controller_interface::ControllerInterface)