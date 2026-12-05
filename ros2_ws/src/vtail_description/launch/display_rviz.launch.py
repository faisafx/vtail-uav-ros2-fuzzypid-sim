import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_desc = get_package_share_directory("vtail_description")
    xacro_file = os.path.join(pkg_desc, "urdf", "vtail_uav.urdf.xacro")
    rviz_cfg = os.path.join(pkg_desc, "rviz", "vtail_fuzzypid.rviz")

    robot_desc = ParameterValue(Command(["xacro ", xacro_file, " prefix:='' is_ghost:=false"]), value_type=str)

    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": robot_desc}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg]),
    ])
