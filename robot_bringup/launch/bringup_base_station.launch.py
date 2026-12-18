import os, yaml
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from tempfile import NamedTemporaryFile

def launch_setup(context, *args, **kwargs):
  namespace = LaunchConfiguration('namespace').perform(context)
  use_udp_bridge = LaunchConfiguration('udp_bridge').perform(context).lower()
  use_rviz = LaunchConfiguration('rviz').perform(context).lower()
  robot_config_paths = [p.strip() for p in LaunchConfiguration('robot_config_paths').perform(context).split(',') if p.strip()] or ['']

  udp_bridge_cmd = Node(
    package = 'udp_bridge',
    executable = 'bridge',
    name = 'udp_bridge',
    namespace = namespace,
    output = 'screen',
    parameters=[{'config_file': os.path.join(get_package_share_directory('udp_bridge'), 'config', 'base.yaml')}],
    condition=IfCondition(use_udp_bridge),
  )

  #image_transport_cmd = Node(
  #  package='image_transport',
  #  executable='republish',
  #  name='image_republisher',
  #  namespace=namespace,
  #  parameters=[{'in_transport': 'compressed', 'out_transport': 'raw'}],
  #  remappings=[
  #    ('in/compressed', '/exomy/camera/color/image_raw/compressed'),
  #    ('out', '/exomy/camera/color/image_raw')
  #  ],
  #  condition=IfCondition(use_udp_bridge),
  #)

  tf_merger_cmd = Node(
     package='tf_merger',
     executable='tf_merger',
     name='tf_merger',
     namespace=namespace,
     parameters=[{'config_paths': robot_config_paths}],
  )

  rviz_cmd = Node(
    package='rviz2',
    executable='rviz2',
    name='rviz2',
    namespace=namespace,
    arguments=['-d', os.path.join(get_package_share_directory('robot_bringup'), 'config', 'open_vins_rs', 'display_ros2.rviz')],
    condition=IfCondition(use_rviz),
    remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
  )

  return [udp_bridge_cmd, tf_merger_cmd, rviz_cmd]

def generate_launch_description():
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='', description='Top-level namespace'
    )

    declare_udp_bridge_cmd = DeclareLaunchArgument(
        'udp_bridge', default_value='true', description='Whether to launch the UDP bridge node'
    )

    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='false', description='Whether to launch RViz'
    )

    declare_robot_config_paths_cmd = DeclareLaunchArgument(
        'robot_config_paths', default_value='', description='Comma-separated list of robot YAML config paths'
    )

    return LaunchDescription([
        declare_namespace_cmd,
        declare_udp_bridge_cmd,
        declare_rviz_cmd,
        declare_robot_config_paths_cmd,
        OpaqueFunction(function=launch_setup)
    ])