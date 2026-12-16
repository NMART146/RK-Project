# Multi-IMU virtual chassis

Gazebo launches the fusion node with all ten IMUs required. `/rpy` and `/snake/imu/rpy` publish fused roll, pitch and yaw in radians. `/snake/imu/fused` publishes the quaternion and aligned inertial measurements. Internal link transforms define the body frame; each IMU orientation is transformed into that frame before quaternion averaging and ESKF correction. The IMU samples must be within 30 ms of each other.

`link_1 -> virtual_chassis` represents the geometric body frame at the centroid. `odom_imu -> virtual_chassis_attitude` is an orientation-only TF in an independent IMU reference frame; its translation is not a position estimate. The simulated orientation reference supplies yaw; without orientation measurements yaw is gyro-integrated and drifts. The standalone geometric node is retained for non-Gazebo use and must not be launched concurrently with fusion on `/rpy`.

Build with `colcon build --symlink-install`, source `install/setup.bash`, and run `ros2 launch snake_gazebo snake_gazebo.launch.py`.

`/snake/distance` publishes cumulative horizontal distance in meters as `std_msgs/msg/Float64`. It integrates fused acceleration from zero initial velocity and accumulates drift.

Shared geometry functions live in `snake_math`; the custom RPY message lives in `snake_interfaces`.
