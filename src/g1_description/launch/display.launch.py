import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory("g1_description")
    model = LaunchConfiguration("model").perform(context)
    path = os.path.join(share, "urdf", model + ".urdf")
    if not os.path.exists(path):
        raise RuntimeError(f"unknown model '{model}'; available: " + ", ".join(
            sorted(f[:-5] for f in os.listdir(os.path.join(share, "urdf")) if f.endswith(".urdf"))))
    with open(path) as f:
        robot_description = f.read()
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz", "display.rviz")]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="g1_29dof_with_hand",
                              description="URDF in g1_description/urdf (without .urdf): g1_29dof_with_hand (Dex3, default) or g1_29dof (no hands)"),
        OpaqueFunction(function=_nodes),
    ])
