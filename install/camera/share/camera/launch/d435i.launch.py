from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config_file = PathJoinSubstitution(
        [FindPackageShare('camera'), 'config', 'd435i.yaml']
    )

    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config_file
    )

    serial_no_arg = DeclareLaunchArgument(
        'serial_no',
        default_value=''
    )
    camera_name_arg = DeclareLaunchArgument(
        'camera_name',
        default_value='d435i'
    )
    namespace_arg = DeclareLaunchArgument(
        'camera_namespace',
        default_value=''
    )
    enable_color_arg = DeclareLaunchArgument(
        'enable_color',
        default_value='true'
    )
    enable_depth_arg = DeclareLaunchArgument(
        'enable_depth',
        default_value='true'
    )
    enable_gyro_arg = DeclareLaunchArgument(
        'enable_gyro',
        default_value='true'
    )
    enable_accel_arg = DeclareLaunchArgument(
        'enable_accel',
        default_value='true'
    )
    enable_pointcloud_arg = DeclareLaunchArgument(
        'enable_pointcloud',
        default_value='false'
    )
    align_depth_arg = DeclareLaunchArgument(
        'align_depth',
        default_value='true'
    )
    enable_sync_arg = DeclareLaunchArgument(
        'enable_sync',
        default_value='true'
    )
    publish_tf_arg = DeclareLaunchArgument(
        'publish_tf',
        default_value='true'
    )
    tf_publish_rate_arg = DeclareLaunchArgument(
        'tf_publish_rate',
        default_value='0.0'
    )
    clip_distance_arg = DeclareLaunchArgument(
        'clip_distance',
        default_value='0.0'
    )
    depth_profile_arg = DeclareLaunchArgument(
        'depth_profile',
        default_value='640x480x30'
    )
    color_profile_arg = DeclareLaunchArgument(
        'color_profile',
        default_value='640x480x30'
    )
    gyro_fps_arg = DeclareLaunchArgument(
        'gyro_fps',
        default_value='200'
    )
    accel_fps_arg = DeclareLaunchArgument(
        'accel_fps',
        default_value='63'
    )

    camera = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        namespace=LaunchConfiguration('camera_namespace'),
        name=LaunchConfiguration('camera_name'),
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'camera_name': LaunchConfiguration('camera_name'),
                'serial_no': LaunchConfiguration('serial_no'),
                'enable_color': LaunchConfiguration('enable_color'),
                'enable_depth': LaunchConfiguration('enable_depth'),
                'enable_gyro': LaunchConfiguration('enable_gyro'),
                'enable_accel': LaunchConfiguration('enable_accel'),
                'pointcloud.enable': LaunchConfiguration('enable_pointcloud'),
                'align_depth.enable': LaunchConfiguration('align_depth'),
                'enable_sync': LaunchConfiguration('enable_sync'),
                'publish_tf': LaunchConfiguration('publish_tf'),
                'tf_publish_rate': LaunchConfiguration('tf_publish_rate'),
                'clip_distance': LaunchConfiguration('clip_distance'),
                'depth_module.profile': LaunchConfiguration('depth_profile'),
                'rgb_camera.profile': LaunchConfiguration('color_profile'),
                'gyro_fps': LaunchConfiguration('gyro_fps'),
                'accel_fps': LaunchConfiguration('accel_fps'),
            },
        ],
    )

    return LaunchDescription([
        config_file_arg,
        serial_no_arg,
        camera_name_arg,
        namespace_arg,
        enable_color_arg,
        enable_depth_arg,
        enable_gyro_arg,
        enable_accel_arg,
        enable_pointcloud_arg,
        align_depth_arg,
        enable_sync_arg,
        publish_tf_arg,
        tf_publish_rate_arg,
        clip_distance_arg,
        depth_profile_arg,
        color_profile_arg,
        gyro_fps_arg,
        accel_fps_arg,
        camera,
    ])
