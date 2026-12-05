import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_desc = get_package_share_directory("vtail_description")
    pkg_ctrl = get_package_share_directory("vtail_fuzzypid_control")

    xacro_file = os.path.join(pkg_desc, "urdf", "vtail_uav.urdf.xacro")
    rviz_cfg = os.path.join(pkg_desc, "rviz", "vtail_fuzzypid.rviz")
    world_file = os.path.join(pkg_desc, "worlds", "vtail_runway.sdf")
    bridge_cfg = os.path.join(pkg_ctrl, "config", "gz_bridge.yaml")

    share_parent = os.path.dirname(pkg_desc)
    models_dir = os.path.join(pkg_desc, "models")
    gz_res = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    new_gz_res = f"{share_parent}:{models_dir}" + (f":{gz_res}" if gz_res else "")

    use_rviz = LaunchConfiguration("use_rviz")
    use_gazebo = LaunchConfiguration("use_gazebo")
    use_plotter = LaunchConfiguration("use_plotter")
    scenario = LaunchConfiguration("scenario")
    mavlink_url = LaunchConfiguration("mavlink_url")

    is_sitl = PythonExpression(["'", scenario, "' == 'sitl_mavlink'"])
    not_sitl = PythonExpression(["'", scenario, "' != 'sitl_mavlink'"])

    robot_desc_fuzzy = ParameterValue(Command(["xacro ", xacro_file, " prefix:='' is_ghost:=false"]), value_type=str)
    robot_desc_classic = ParameterValue(Command(["xacro ", xacro_file, " prefix:='classic_' is_ghost:=true"]), value_type=str)

    nodes = [
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("use_gazebo", default_value="true"),
        DeclareLaunchArgument("use_plotter", default_value="true"),
        DeclareLaunchArgument("scenario", default_value="rc_udp"),
        DeclareLaunchArgument("mavlink_url", default_value="auto"),
        SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=new_gz_res),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="rsp_fuzzypid",
            parameters=[{"robot_description": robot_desc_fuzzy}],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace="classic",
            name="rsp_classic",
            condition=IfCondition(not_sitl),
            parameters=[{"robot_description": robot_desc_classic}],
        ),
        Node(
            package="vtail_fuzzypid_control",
            executable="vtail_closedloop_node",
            name="vtail_closedloop_node",
            condition=IfCondition(not_sitl),
            output="screen",
            parameters=[{"scenario": scenario, "loop_demo": True, "enable_wrapper_shaper": True}],
        ),
        Node(
            package="vtail_fuzzypid_control",
            executable="vtail_mavlink_bridge.py",
            name="vtail_mavlink_bridge",
            condition=IfCondition(is_sitl),
            output="screen",
            parameters=[{"mavlink_url": mavlink_url, "stream_hz": 30.0}],
        ),
        Node(
            package="vtail_fuzzypid_control",
            executable="vtail_response_plotter.py",
            name="vtail_response_plotter",
            condition=IfCondition(use_plotter),
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            condition=IfCondition(use_rviz),
            arguments=["-d", rviz_cfg],
        ),
    ]

    # Add Gazebo Harmonic launch if ros_gz_sim is installed
    try:
        pkg_ros_gz = get_package_share_directory("ros_gz_sim")
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz, "launch", "gz_sim.launch.py")),
                condition=IfCondition(use_gazebo),
                launch_arguments={"gz_args": f"-r {world_file}"}.items(),
            )
        )
        nodes.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="ros_gz_joint_bridge",
                condition=IfCondition(use_gazebo),
                parameters=[{"config_file": bridge_cfg}],
            )
        )
        nodes.append(
            Node(
                package="vtail_fuzzypid_control",
                executable="vtail_gz_sync_node",
                name="vtail_gz_sync_node",
                condition=IfCondition(use_gazebo),
                parameters=[{"hide_classic": is_sitl}],
                output="screen",
            )
        )
    except Exception:
        pass

    return LaunchDescription(nodes)
