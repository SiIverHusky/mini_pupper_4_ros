#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare("mini_pupper_4_description")
    gazebo_share = FindPackageShare("mini_pupper_4_gazebo")
    model_path = PathJoinSubstitution(
        [gazebo_share, "urdf", "mini_pupper_4_gazebo.urdf.xacro"]
    )
    rviz_config = PathJoinSubstitution(
        [description_share, "rviz", "mini_pupper_4.rviz"]
    )

    world = LaunchConfiguration("world")
    world_name = LaunchConfiguration("world_name")
    run_immediately = LaunchConfiguration("run_immediately")
    headless = LaunchConfiguration("headless")
    controllers = LaunchConfiguration("controllers")
    lidar = LaunchConfiguration("lidar")
    odometry = LaunchConfiguration("odometry")
    rviz_display = LaunchConfiguration("rviz_display")
    run_flag = PythonExpression(
        ["'-r ' if '", run_immediately, "' == 'true' else ''"]
    )
    headless_flag = PythonExpression(
        ["'-s ' if '", headless, "' == 'true' else ''"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=PathJoinSubstitution(
                    [gazebo_share, "worlds", "mini_pupper_4.sdf"]
                ),
                description="Gazebo world name or absolute SDF path.",
            ),
            DeclareLaunchArgument(
                "run_immediately",
                default_value="false",
                description="Start physics immediately; false leaves Gazebo paused.",
            ),
            DeclareLaunchArgument(
                "world_name",
                default_value="mini_pupper_4",
                description="Gazebo world name used by the model spawner.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Open the preconfigured RViz2 view beside Gazebo.",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run only the Gazebo server, without its GUI.",
            ),
            DeclareLaunchArgument(
                "controllers",
                default_value="false",
                description="Enable ros2_control and spawn position controllers.",
            ),
            DeclareLaunchArgument(
                "lidar",
                default_value="false",
                description="Attach a simulated LD06 and bridge /scan.",
            ),
            DeclareLaunchArgument(
                "odometry",
                default_value="false",
                description="Publish Gazebo ground-truth /odom and odom->base_link TF.",
            ),
            DeclareLaunchArgument(
                "spawn_x", default_value="0.0", description="Initial model X position."
            ),
            DeclareLaunchArgument(
                "spawn_y", default_value="0.0", description="Initial model Y position."
            ),
            DeclareLaunchArgument(
                "spawn_yaw", default_value="0.0", description="Initial model yaw."
            ),
            DeclareLaunchArgument(
                "rviz_display",
                default_value=EnvironmentVariable("RVIZ_DISPLAY", default_value=":100"),
                description="X display for the separate RViz2 noVNC desktop.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
                    )
                ),
                launch_arguments={
                    "gz_args": [run_flag, headless_flag, "-v 3 ", world],
                    "on_exit_shutdown": "true",
                }.items(),
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=[
                    "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model"
                ],
                condition=UnlessCondition(controllers),
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
                condition=IfCondition(lidar),
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry"],
                condition=IfCondition(odometry),
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"],
                condition=IfCondition(odometry),
                output="screen",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command(
                                [
                                    "xacro ", model_path,
                                    " use_ros2_control:=", controllers,
                                    " lidar:=", lidar,
                                    " odometry:=", odometry,
                                ]
                            ),
                            value_type=str,
                        ),
                        "publish_frequency": 30.0,
                        "use_sim_time": True,
                    }
                ],
                output="screen",
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-topic",
                    "robot_description",
                    "-world",
                    world_name,
                    "-name",
                    "mini_pupper_4_plus",
                    "-z",
                    "0.25",
                    "-x",
                    LaunchConfiguration("spawn_x"),
                    "-y",
                    LaunchConfiguration("spawn_y"),
                    "-Y",
                    LaunchConfiguration("spawn_yaw"),
                ],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_state_broadcaster"],
                condition=IfCondition(controllers),
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=["joint_trajectory_controller"],
                condition=IfCondition(controllers),
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": True}],
                additional_env={"DISPLAY": rviz_display},
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
        ]
    )
