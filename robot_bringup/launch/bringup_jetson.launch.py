import os, yaml
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory
from tempfile import NamedTemporaryFile

def launch_setup(context, *args, **kwargs):
  namespace = LaunchConfiguration('namespace').perform(context)
  use_udp_bridge = LaunchConfiguration('udp_bridge').perform(context).lower()
  use_rviz = LaunchConfiguration('rviz').perform(context).lower()

  realsense_cmd = GroupAction([
    SetRemap(src='/tf', dst='/exomy/tf'),
    SetRemap(src='/tf_static', dst='/exomy/tf_static'),
    IncludeLaunchDescription(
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
    )
  ])

  openvins_cmd = Node(
    package="ov_msckf",
    executable="run_subscribe_msckf",
    namespace=namespace,
    output='screen',
    parameters=[
      {"verbosity": "INFO"},
      {"use_stereo": False},
      {"max_cameras": 1},
      {"save_total_state": False},
      {"config_path": os.path.join(get_package_share_directory('robot_bringup'), 'config', 'open_vins_rs', 'camera_a', 'estimator_config_320.yaml')},
    ],
  remappings=[("/tf", "tf_ov"), ("/tf_static", "tf_static_ov")], # i would like to disable this entirely, but openvins has no option to disable tf publishing, so we remap it to a dummy topic
  )

  udp_bridge_cmd = Node(
    package='udp_bridge',
    executable='bridge',
    namespace=namespace,
    output='screen',
    parameters=[
        {"config_file": os.path.join(get_package_share_directory('udp_bridge'), 'config', 'jetson.yaml')},
    ],
    condition=IfCondition(use_udp_bridge),
  )

  rviz_cmd = Node(
    package='rviz2',
    executable='rviz2',
    name='rviz2',
    namespace=namespace,
    arguments=['-d', os.path.join(get_package_share_directory('exomy_description'), 'config', 'open_vins', 'display_ros2.rviz')],
    condition=IfCondition(use_rviz),
    remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
  )

  return [realsense_cmd, openvins_cmd, udp_bridge_cmd,  rviz_cmd]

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

    return LaunchDescription([
        declare_namespace_cmd,
        declare_udp_bridge_cmd,
        declare_rviz_cmd,
        OpaqueFunction(function=launch_setup)
    ])
