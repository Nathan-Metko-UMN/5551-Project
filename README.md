Using file structure, and dockerfile layout from https://github.com/ros-controls/ros2_control_demos/blob/master/example_7/CMakeLists.txt

https://classic.gazebosim.org/tutorials/?tut=ros_urdf

https://wiki.ros.org/urdf/Tutorials

https://wiki.ros.org/urdf/Tutorials/Using%20a%20URDF%20in%20Gazebo




## Running

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robot --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
ros2 launch robot gazebo.launch.py


ros2 launch ros_gz_sim gz_sim.launch.py gz_args:=shapes.sdf

ros2 launch urdf_tutorial display.launch.py model:=/workspaces/5551-Project/robot/discription/udrf/robot.urdf.xacro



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




# Tests

## test 1
Using 
task_weights << 1, 1, 1, 1, 1, 1;
joint_weights << 10, 10, 100, 3, 1, 3, 3, 1, 1;
null_space_gain 0
[Test one](docs/5551_ik_demo_1.gif)


## test 2 