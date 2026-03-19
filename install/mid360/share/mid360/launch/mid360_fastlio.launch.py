from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mid360_launch = PathJoinSubstitution(
        [FindPackageShare('mid360'), 'launch', 'mid360.launch.py']
    )
    default_config = PathJoinSubstitution(
        [FindPackageShare('mid360'), 'config', 'fastlio_mid360.yaml']
    )

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mid360_launch),
        launch_arguments={
            'config_file': LaunchConfiguration('livox_config_file'),
            'frame_id': LaunchConfiguration('frame_id'),
            'xfer_format': LaunchConfiguration('xfer_format'),
            'multi_topic': LaunchConfiguration('multi_topic'),
            'data_src': LaunchConfiguration('data_src'),
            'publish_freq': LaunchConfiguration('publish_freq'),
            'output_type': LaunchConfiguration('output_type'),
            'bd_code': LaunchConfiguration('bd_code'),
        }.items(),
    )

    fastlio = Node(
        package='fastlio2',
        executable='lio_node',
        name='fastlio2',
        output='screen',
        parameters=[{
            'config_path': LaunchConfiguration('fastlio_config'),
            'save_map_path': LaunchConfiguration('save_map_path'),
            'save_map_on_shutdown': LaunchConfiguration('save_map_on_shutdown'),
            'save_map_service': LaunchConfiguration('save_map_service'),
        }],
    )

    return LaunchDescription([
        SetEnvironmentVariable('LD_PRELOAD', '/lib/x86_64-linux-gnu/libusb-1.0.so.0'),
        DeclareLaunchArgument(
            'livox_config_file',
            default_value=PathJoinSubstitution([FindPackageShare('mid360'), 'config', 'mid360.json'])
        ),
        DeclareLaunchArgument('frame_id', default_value='mid360_frame'),
        DeclareLaunchArgument('xfer_format', default_value='1'),
        DeclareLaunchArgument('multi_topic', default_value='0'),
        DeclareLaunchArgument('data_src', default_value='0'),
        DeclareLaunchArgument('publish_freq', default_value='10.0'),
        DeclareLaunchArgument('output_type', default_value='0'),
        DeclareLaunchArgument('bd_code', default_value='livox0000000001'),
        DeclareLaunchArgument('fastlio_config', default_value=default_config),
        DeclareLaunchArgument('save_map_path', default_value='/tmp/mid360_fastlio_map.pcd'),
        DeclareLaunchArgument('save_map_on_shutdown', default_value='false'),
        DeclareLaunchArgument('save_map_service', default_value='/fastlio2/save_map'),
        driver,
        fastlio,
    ])
