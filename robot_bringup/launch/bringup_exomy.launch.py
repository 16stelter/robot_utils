import os, yaml
from tempfile import NamedTemporaryFile
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, EqualsSubstitution
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    namespace = LaunchConfiguration('namespace').perform(context)
    ns_prefix = f"{namespace}/" if namespace else ""
    use_arducam = LaunchConfiguration('arducam').perform(context).lower()
    use_udp_bridge = LaunchConfiguration('udp_bridge').perform(context).lower()
    robot_lowlevel_dir = get_package_share_directory('exomy')
    robot_desc_dir = get_package_share_directory('exomy_description')

    robot_lowlevel_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_lowlevel_dir, 'exomy.launch.py')),
            launch_arguments={'namespace': namespace}.items())

    arducam_node_cmd = Node(
        package = 'arducam_rclpy_tof_pointcloud',
        executable = 'tof_pointcloud',
        name = 'tof_pointcloud',
        namespace = namespace,
        output = 'screen',
        parameters=[{'namespace': ''},
                    {'margin_x': 20},
                    {'margin_y': 10}],
        condition=IfCondition(use_arducam),
    )

    udp_bridge_cmd = Node (
        package = 'udp_bridge',
        executable = 'bridge',
        name = 'udp_bridge',
        namespace = namespace,
        output = 'screen',
        parameters=[{'config_file': os.path.join(get_package_share_directory('udp_bridge'), 'config', 'exomy.yaml')}],
        condition=IfCondition(use_udp_bridge),
    )

    robot_desc_cmd = IncludeLaunchDescription(
      PythonLaunchDescriptionSource(
        os.path.join(robot_desc_dir, 'launch', 'robot.launch.py')),
        launch_arguments={'namespace': namespace, 'prefix': ns_prefix}.items())

    odom_cmd = Node(
        package='exomy',
        executable='odometry_node',
        name='odometry_node',
        namespace=namespace,
        output='screen',
        parameters=[{'namespace': namespace}],
        remappings=[("odomimu", "jetson/odomimu")],
    )

    control_cmd = Node(
        package='control',
        executable='purepursuit',
        name='purepursuit',
        namespace=namespace,
        output='screen',
        parameters=[{'namespace': namespace}],
    )

    return [robot_desc_cmd, robot_lowlevel_cmd, arducam_node_cmd, udp_bridge_cmd, odom_cmd, control_cmd]

def generate_launch_description():
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='', description='Top-level namespace'
    )

    declare_arducam_cmd = DeclareLaunchArgument(
        'arducam', default_value='false', description='Whether to launch the Arducam ToF camera node'
    )

    declare_udp_bridge_cmd = DeclareLaunchArgument(
        'udp_bridge', default_value='true', description='Whether to launch the UDP bridge node'
    )

    return LaunchDescription([
        declare_namespace_cmd,
        declare_arducam_cmd,
        declare_udp_bridge_cmd,
        OpaqueFunction(function=launch_setup)
    ])
