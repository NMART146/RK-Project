import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gz_args = LaunchConfiguration("gz_args")
    use_rviz = LaunchConfiguration("rviz")

    declare_gz_args = DeclareLaunchArgument(
        "gz_args",
        default_value="-r empty.sdf",
        description="Arguments for gz sim (add -s for headless server only)",
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="Start RViz",
    )

    urdf_path = PathJoinSubstitution(
        [FindPackageShare("snake_description"), "urdf", "snake_robot.urdf.xacro"]
    )
    snake_gait_params = PathJoinSubstitution(
        [FindPackageShare("snake_gait"), "config", "snake_gait_config.yaml"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("snake_bringup"), "rviz", "snake.rviz"]
    )

    gz_resource_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.path.dirname(get_package_share_directory("snake_description")),
    )

    robot_description_content = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", urdf_path, " gazebo:=true"]),
        value_type=str,
    )
    robot_description = {"robot_description": robot_description_content}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
    )

    imu_bridge_args = [
        f"/snakebot/link_{i}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU"
        for i in range(1, 11)
    ]
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/snakebot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/model/snakebot/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            *imu_bridge_args,
        ],
        remappings=[("/model/snakebot/pose", "/tf")],
        output="screen",
    )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[robot_description, {"use_sim_time": True}, {"publish_frequency": 100.0}],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "snakebot", "-z", "0.03"],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["snake_gait_controller"],
    )

    snake_gait_node = Node(
        package="snake_gait",
        executable="snake_gait_node",
        parameters=[snake_gait_params, {"use_sim_time": True}],
        output="screen",
    )

    multi_imu_node = Node(
        package="snake_localization",
        executable="multi_imu_fusion",
        parameters=[
            {"use_sim_time": True},
            {"link_count": 10},
            {"minimum_sensors": 10},
            {"world_frame": "odom"},
            {"imu_frame": "virtual_chassis"},
            {"rpy_topic": "/rpy"},
            {"publish_tf": True},
        ],
        output="screen",
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        output="screen",
        condition=IfCondition(use_rviz),
    )

    start_jsb_after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[joint_state_broadcaster_spawner])
    )
    start_controller_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[robot_controller_spawner],
        )
    )
    start_gait_after_controller = RegisterEventHandler(
        OnProcessExit(target_action=robot_controller_spawner, on_exit=[snake_gait_node])
    )

    return LaunchDescription(
        [
            declare_gz_args,
            declare_rviz,
            gz_resource_path,
            gazebo,
            clock_bridge,
            robot_state_pub_node,
            spawn_robot,
            start_jsb_after_spawn,
            start_controller_after_jsb,
            start_gait_after_controller,
            multi_imu_node,
            rviz2,
        ]
    )