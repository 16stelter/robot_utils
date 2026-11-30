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
    use_realsense = LaunchConfiguration('realsense').perform(context).lower()
    use_udp_bridge = LaunchConfiguration('udp_bridge').perform(context).lower()
    robot_lowlevel_dir = get_package_share_directory('go2_lowlevel')

    robot_lowlevel_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_lowlevel_dir, 'lowlevel.launch.py')),
            launch_arguments={'namespace': namespace}.items())

    realsense_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
            launch_arguments={
                'camera_namespace': namespace,
                'initial_reset': 'true',
                'enable_gyro': 'true',
                'enable_accel': 'true',
                'unite_imu_method': '2',
                'rgb_camera.color_profile': '320x240x60',
                'enable_depth': 'false'
            }.items(),
            condition=IfCondition(use_realsense),
    )

    udp_bridge_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('udp_bridge'), 'launch', 'udp_bridge.launch.py')),
            launch_arguments={
                'namespace': namespace,
                'config_file': 'unitree.yaml',
            }.items(),
            condition=IfCondition(use_udp_bridge),
    )

    control_cmd = Node(
        package='control',
        executable='purepursuit',
        name='purepursuit',
        namespace=namespace,
        output='screen',
        parameters=[{'namespace': namespace}],
    )

    return [robot_lowlevel_cmd, realsense_cmd, udp_bridge_cmd, control_cmd]

def generate_launch_description():
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='', description='Top-level namespace'
    )

    declare_realsense_cmd = DeclareLaunchArgument(
        'realsense', default_value='true', description='Whether to launch the Realsense camera node'
    )

    declare_udp_bridge_cmd = DeclareLaunchArgument(
        'udp_bridge', default_value='true', description='Whether to launch the UDP bridge node'
    )

    declare_hesai_cmd = DeclareLaunchArgument(
        'hesai', default_value='false', description='Whether to launch the Hesai lidar node'
    )

    return LaunchDescription([
        declare_namespace_cmd,
        declare_realsense_cmd,
        declare_udp_bridge_cmd,
        declare_hesai_cmd,
        OpaqueFunction(function=launch_setup)
    ])
