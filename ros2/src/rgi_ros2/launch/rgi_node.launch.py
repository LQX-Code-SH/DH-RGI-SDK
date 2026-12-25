"""Launch the RGI gripper ROS 2 node.

Examples:
  ros2 launch rgi_ros2 rgi_node.launch.py port:=/dev/ttyUSB0 dev_id:=1
  ros2 launch rgi_ros2 rgi_node.launch.py namespace:=/rgi/left_grip \
      port:=/dev/ttyUSB1 stroke_m:=0.014
  ros2 launch rgi_ros2 rgi_node.launch.py namespace:=/rgi/mock mock:=true \
      stroke_m:=0.05
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("namespace", default_value="/rgi"),
        DeclareLaunchArgument("node_name", default_value="gripper"),
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("dev_id", default_value="1"),
        DeclareLaunchArgument("baudrate", default_value="115200"),
        DeclareLaunchArgument("parity", default_value="none"),
        DeclareLaunchArgument("stop_bits", default_value="1"),
        DeclareLaunchArgument("timeout", default_value="0.2"),
        DeclareLaunchArgument("retries", default_value="2"),
        DeclareLaunchArgument("poll_rate_hz", default_value="10.0"),
        DeclareLaunchArgument("stroke_m", default_value="0.0"),
        DeclareLaunchArgument("frame_id", default_value="rgi"),
        DeclareLaunchArgument("auto_initialize_on_start", default_value="false"),
        DeclareLaunchArgument("default_force_pct", default_value="50"),
        DeclareLaunchArgument("default_speed_pct", default_value="50"),
        DeclareLaunchArgument("default_rotate_force_pct", default_value="30"),
        DeclareLaunchArgument("default_rotate_speed_pct", default_value="30"),
        DeclareLaunchArgument("motion_timeout_s", default_value="30.0"),
        DeclareLaunchArgument("rotate_timeout_s", default_value="30.0"),
        DeclareLaunchArgument("init_timeout_s", default_value="10.0"),
        DeclareLaunchArgument("cmd_timeout_s", default_value="0.0"),
        DeclareLaunchArgument("reconnect_interval_s", default_value="1.0"),
        DeclareLaunchArgument("allow_recalibrate", default_value="false"),
        DeclareLaunchArgument("mock", default_value="false"),
    ]

    def p(name, value_type=str):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    node = Node(
        package="rgi_ros2",
        executable="rgi_ros2_node",
        name=LaunchConfiguration("node_name"),
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[{
            "port": p("port", str),
            "dev_id": p("dev_id", int),
            "baudrate": p("baudrate", int),
            "parity": p("parity", str),
            "stop_bits": p("stop_bits", int),
            "timeout": p("timeout", float),
            "retries": p("retries", int),
            "poll_rate_hz": p("poll_rate_hz", float),
            "stroke_m": p("stroke_m", float),
            "frame_id": p("frame_id", str),
            "auto_initialize_on_start": p("auto_initialize_on_start", bool),
            "default_force_pct": p("default_force_pct", int),
            "default_speed_pct": p("default_speed_pct", int),
            "default_rotate_force_pct": p("default_rotate_force_pct", int),
            "default_rotate_speed_pct": p("default_rotate_speed_pct", int),
            "motion_timeout_s": p("motion_timeout_s", float),
            "rotate_timeout_s": p("rotate_timeout_s", float),
            "init_timeout_s": p("init_timeout_s", float),
            "cmd_timeout_s": p("cmd_timeout_s", float),
            "reconnect_interval_s": p("reconnect_interval_s", float),
            "allow_recalibrate": p("allow_recalibrate", bool),
            "mock": p("mock", bool),
        }],
    )
    return LaunchDescription(args + [node])
