from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mid360_fastlio_launch = PathJoinSubstitution(
        [FindPackageShare('mid360'), 'launch', 'mid360_fastlio.launch.py']
    )
    relocalization_launch = PathJoinSubstitution(
        [FindPackageShare('mid360'), 'launch', 'relocalization.launch.py']
    )
    fastlio_config = PathJoinSubstitution(
        [FindPackageShare('mid360'), 'config', 'fastlio_mid360.yaml']
    )

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(mid360_fastlio_launch),
        launch_arguments={
            'livox_config_file': LaunchConfiguration('livox_config_file'),
            'frame_id': LaunchConfiguration('frame_id'),
            'xfer_format': LaunchConfiguration('xfer_format'),
            'multi_topic': LaunchConfiguration('multi_topic'),
            'data_src': LaunchConfiguration('data_src'),
            'publish_freq': LaunchConfiguration('publish_freq'),
            'output_type': LaunchConfiguration('output_type'),
            'bd_code': LaunchConfiguration('bd_code'),
            'fastlio_config': LaunchConfiguration('fastlio_config'),
            'save_map_path': LaunchConfiguration('save_map_path'),
            'save_map_on_shutdown': LaunchConfiguration('save_map_on_shutdown'),
            'save_map_service': LaunchConfiguration('save_map_service'),
        }.items(),
    )

    relocalization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(relocalization_launch),
        launch_arguments={
            'map_path': LaunchConfiguration('map_path'),
            'scan_topic': LaunchConfiguration('scan_topic'),
            'initial_pose_topic': LaunchConfiguration('initial_pose_topic'),
            'service_name': LaunchConfiguration('service_name'),
            'pose_topic': LaunchConfiguration('pose_topic'),
            'global_pose_topic': LaunchConfiguration('global_pose_topic'),
            'map_frame': LaunchConfiguration('map_frame'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'lidar_frame': LaunchConfiguration('lidar_frame'),
            'odom_topic': LaunchConfiguration('odom_topic'),
            'publish_tf': LaunchConfiguration('publish_tf'),
            'tf_rate_hz': LaunchConfiguration('tf_rate_hz'),
            'map_voxel_size': LaunchConfiguration('map_voxel_size'),
            'scan_voxel_size': LaunchConfiguration('scan_voxel_size'),
            'max_map_points': LaunchConfiguration('max_map_points'),
            'max_scan_points': LaunchConfiguration('max_scan_points'),
            'map_crop_radius': LaunchConfiguration('map_crop_radius'),
            'max_iterations': LaunchConfiguration('max_iterations'),
            'max_correspondence_distance': LaunchConfiguration('max_correspondence_distance'),
            'translation_epsilon': LaunchConfiguration('translation_epsilon'),
            'rotation_epsilon': LaunchConfiguration('rotation_epsilon'),
            'fitness_threshold': LaunchConfiguration('fitness_threshold'),
            'guess_timeout_sec': LaunchConfiguration('guess_timeout_sec'),
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
    )

    return LaunchDescription([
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
        DeclareLaunchArgument('fastlio_config', default_value=fastlio_config),
        DeclareLaunchArgument('save_map_path', default_value='/tmp/mid360_fastlio_map.pcd'),
        DeclareLaunchArgument('save_map_on_shutdown', default_value='false'),
        DeclareLaunchArgument('save_map_service', default_value='/fastlio2/save_map'),
        DeclareLaunchArgument('map_path', default_value=''),
        DeclareLaunchArgument('scan_topic', default_value='/world_cloud'),
        DeclareLaunchArgument('initial_pose_topic', default_value='/initialpose'),
        DeclareLaunchArgument('service_name', default_value='relocalize'),
        DeclareLaunchArgument('pose_topic', default_value='relocalized_pose'),
        DeclareLaunchArgument('global_pose_topic', default_value='global_pose'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('lidar_frame', default_value='mid360_frame'),
        DeclareLaunchArgument('odom_topic', default_value='/lio_odom'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('tf_rate_hz', default_value='5.0'),
        DeclareLaunchArgument('map_voxel_size', default_value='0.4'),
        DeclareLaunchArgument('scan_voxel_size', default_value='0.2'),
        DeclareLaunchArgument('max_map_points', default_value='30000'),
        DeclareLaunchArgument('max_scan_points', default_value='6000'),
        DeclareLaunchArgument('map_crop_radius', default_value='25.0'),
        DeclareLaunchArgument('max_iterations', default_value='20'),
        DeclareLaunchArgument('max_correspondence_distance', default_value='1.5'),
        DeclareLaunchArgument('translation_epsilon', default_value='0.02'),
        DeclareLaunchArgument('rotation_epsilon', default_value='0.01'),
        DeclareLaunchArgument('fitness_threshold', default_value='0.35'),
        DeclareLaunchArgument('guess_timeout_sec', default_value='60.0'),
        mapping,
        relocalization,
        rviz,
    ])
