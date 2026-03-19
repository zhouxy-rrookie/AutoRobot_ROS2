from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare('mid360')
    driver_launch = PathJoinSubstitution([package_share, 'launch', 'mid360.launch.py'])
    default_rviz_config = PathJoinSubstitution(
        [FindPackageShare('livox_ros_driver2'), 'config', 'display_point_cloud_ROS2.rviz']
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config
    )

    mid360_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(driver_launch),
        launch_arguments={
            'config_file': LaunchConfiguration('config_file'),
            'frame_id': LaunchConfiguration('frame_id'),
            'xfer_format': LaunchConfiguration('xfer_format'),
            'multi_topic': LaunchConfiguration('multi_topic'),
            'data_src': LaunchConfiguration('data_src'),
            'publish_freq': LaunchConfiguration('publish_freq'),
            'output_type': LaunchConfiguration('output_type'),
            'bd_code': LaunchConfiguration('bd_code'),
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([package_share, 'config', 'mid360.json'])
        ),
        DeclareLaunchArgument('frame_id', default_value='mid360_frame'),
        DeclareLaunchArgument('xfer_format', default_value='0'),
        DeclareLaunchArgument('multi_topic', default_value='0'),
        DeclareLaunchArgument('data_src', default_value='0'),
        DeclareLaunchArgument('publish_freq', default_value='10.0'),
        DeclareLaunchArgument('output_type', default_value='0'),
        DeclareLaunchArgument('bd_code', default_value='livox0000000001'),
        rviz_config_arg,
        mid360_launch,
        rviz,
    ])
