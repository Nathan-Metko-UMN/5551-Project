Using file structure, and dockerfile layout from https://github.com/ros-controls/ros2_control_demos/blob/master/example_7/CMakeLists.txt

https://classic.gazebosim.org/tutorials/?tut=ros_urdf

https://wiki.ros.org/urdf/Tutorials

https://wiki.ros.org/urdf/Tutorials/Using%20a%20URDF%20in%20Gazebo




## Running
have open in container firstly

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robot --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
ros2 launch robot gazebo.launch.py


## moving the robot
switch controlers:
ros2 control switch_controllers --deactivate robot_controller --activate base_controller arm_controller

# base: [vx, vy, ω] in the world frame (velocity)
ros2 topic pub --once /base_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.1, 0.0, 0.0]}"
# arm: [yaw, shoulder, elbow, forearm_twist, wrist_pitch, wrist_yaw] in radians (position)
ros2 topic pub --once /arm_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.5, -1.0, 0.5, 0.0, 0.3, 0.0]}"

Switch back
ros2 control switch_controllers --deactivate base_controller arm_controller --activate robot_controller

# wire

Claude generated wire helpers.
Define points in wire.yaml and a spline will be fitted to those points and shown in gazebo and used for trogetory generation.

# IK controller

All desisions made by me on what to implment and why, helped by claude to implment.

# Tests

## test 1
Using 
task_weights << 1, 1, 1, 1, 1, 1;
joint_weights << 10, 10, 100, 3, 1, 3, 3, 1, 1;
null_space_gain 0
![Test one](docs/5551_ik_demo_1.gif)

## Joint limit issue
Joint limits were not respected and the sholder was pined down
![joint limit issue](docs/5551_ik_joint_limit_issue.gif)

## Heavily punish chassis movement

Make the arm do as much work as posable
![colision](docs/5551_ik_arm%20proirity.gif)
arm ran into itself

## Heavily punish arm movement

Make the chassis do as much work as posable
![chassis](docs/5551_ik_chassis%20proirity.gif)
chassis is forced to move fast and arm does not track well.

## No sholder bias 

Ground contact because the sholder was free to go anywhere and it went low and contacted the ground.
![ground contact](docs/5551_ik_ground_contact.gif)

## No feed forward
Without feed forward there was always some error, and it's worse at bends
![overshoot](docs/5551_ik_overshooting.gif)

# Final results
task weights 1, 1, 1, 1, 1, 0 (no ring roll)
joint_weights 30, 30, 100000, 3, 1, 3, 3, 1, 1
null_space_mask 0, 0, 0, 0, 1, 0, 0, 0, 0 (only bias sholder)
rest_posture 0, 0, 0, 0, -1.1, 0, 0, 0, 0 (position biased to)
null_space_gain = 4.0
velocity_memory = 0.8 (bias towards keeping a similar velocity)
max velo along wire = 0.3 m/s
max accel along wire = 0.2 m/s^2

![ogwire](docs/5551_ik_og_wire.gif)

![straight](docs/5551_straight.gif)

![higharch](docs/5551_ik_high_arch.gif)

![climb](docs/5551_climb.gif)

![hairpin](docs/5551_ik_hairpin2.gif)

![90](docs/5551_ik_90deg2.gif)

![zigzag](docs/5551_ik_wire.gif)


