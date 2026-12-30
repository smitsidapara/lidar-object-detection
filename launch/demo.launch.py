"""Play a KITTI drive, find objects and show both in RViz.

ros2 launch lidar_object_detection demo.launch.py drive:=/full/path/to/..._sync
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PACKAGE = "lidar_object_detection"


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drive", description="Full path of a KITTI folder ending in _sync"),
        DeclareLaunchArgument("rate", default_value="10.0", description="Scans per second"),
        DeclareLaunchArgument("baseline", default_value="false", description="Use the simple first version"),
        DeclareLaunchArgument("group_distance", default_value="0.7", description="Metres between points of one object"),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz"),
        Node(package=PACKAGE, executable="kitti_player_node", output="screen", parameters=[{
            "drive": ParameterValue(LaunchConfiguration("drive"), value_type=str),
            "rate": ParameterValue(LaunchConfiguration("rate"), value_type=float),
        }]),
        Node(package=PACKAGE, executable="detector_node", output="screen", parameters=[{
            "baseline": ParameterValue(LaunchConfiguration("baseline"), value_type=bool),
            "group_distance": ParameterValue(LaunchConfiguration("group_distance"), value_type=float),
        }]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([FindPackageShare(PACKAGE), "rviz", "demo.rviz"])]),
    ])
