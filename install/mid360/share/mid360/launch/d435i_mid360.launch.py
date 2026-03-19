from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_launch = PathJoinSubstitution(
        [FindPackageShare('camera'), 'launch', 'd435i.launch.py']
    )
    lidar_launch = PathJoinSubstitution(
        [FindPackageShare('mid360'), 'launch', 'mid360.launch.py']
    )

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(camera_launch),
        launch_arguments={
            'serial_no': LaunchConfiguration('serial_no'),
            'camera_name': LaunchConfiguration('camera_name'),
            'camera_namespace': LaunchConfiguration('camera_namespace'),
            'enable_color': LaunchConfiguration('enable_color'),
            'enable_depth': LaunchConfiguration('enable_depth'),
            'enable_gyro': LaunchConfiguration('enable_gyro'),
            'enable_accel': LaunchConfiguration('enable_accel'),
            'enable_pointcloud': LaunchConfiguration('enable_pointcloud'),
            'align_depth': LaunchConfiguration('align_depth'),
            'enable_sync': LaunchConfiguration('enable_sync'),
            'publish_tf': LaunchConfiguration('publish_tf'),
            'tf_publish_rate': LaunchConfiguration('tf_publish_rate'),
            'clip_distance': LaunchConfiguration('clip_distance'),
            'depth_profile': LaunchConfiguration('depth_profile'),
            'color_profile': LaunchConfiguration('color_profile'),
            'gyro_fps': LaunchConfiguration('gyro_fps'),
            'accel_fps': LaunchConfiguration('accel_fps'),
        }.items(),
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(lidar_launch),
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

    return LaunchDescription([
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('camera_name', default_value='d435i'),
        DeclareLaunchArgument('camera_namespace', default_value=''),
        DeclareLaunchArgument('enable_color', default_value='true'),
        DeclareLaunchArgument('enable_depth', default_value='true'),
        DeclareLaunchArgument('enable_gyro', default_value='true'),
        DeclareLaunchArgument('enable_accel', default_value='true'),
        DeclareLaunchArgument('enable_pointcloud', default_value='true'),
        DeclareLaunchArgument('align_depth', default_value='true'),
        DeclareLaunchArgument('enable_sync', default_value='true'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('tf_publish_rate', default_value='0.0'),
        DeclareLaunchArgument('clip_distance', default_value='0.0'),
        DeclareLaunchArgument('depth_profile', default_value='640x480x30'),
        DeclareLaunchArgument('color_profile', default_value='640x480x30'),
        DeclareLaunchArgument('gyro_fps', default_value='200'),
        DeclareLaunchArgument('accel_fps', default_value='63'),
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([FindPackageShare('mid360'), 'config', 'mid360.json'])
        ),
        DeclareLaunchArgument('frame_id', default_value='mid360_frame'),
        DeclareLaunchArgument('xfer_format', default_value='0'),
        DeclareLaunchArgument('multi_topic', default_value='0'),
        DeclareLaunchArgument('data_src', default_value='0'),
        DeclareLaunchArgument('publish_freq', default_value='10.0'),
        DeclareLaunchArgument('output_type', default_value='0'),
        DeclareLaunchArgument('bd_code', default_value='livox0000000001'),
        camera,
        lidar,
    ])
