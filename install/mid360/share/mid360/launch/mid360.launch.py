from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config_file = PathJoinSubstitution(
        [FindPackageShare('mid360'), 'config', 'mid360.json']
    )

    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config_file
    )
    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='mid360_frame'
    )
    xfer_format_arg = DeclareLaunchArgument(
        'xfer_format',
        default_value='0'
    )
    multi_topic_arg = DeclareLaunchArgument(
        'multi_topic',
        default_value='0'
    )
    data_src_arg = DeclareLaunchArgument(
        'data_src',
        default_value='0'
    )
    publish_freq_arg = DeclareLaunchArgument(
        'publish_freq',
        default_value='10.0'
    )
    output_type_arg = DeclareLaunchArgument(
        'output_type',
        default_value='0'
    )
    bd_code_arg = DeclareLaunchArgument(
        'bd_code',
        default_value='livox0000000001'
    )

    driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='mid360',
        output='screen',
        parameters=[
            {
                'xfer_format': LaunchConfiguration('xfer_format'),
                'multi_topic': LaunchConfiguration('multi_topic'),
                'data_src': LaunchConfiguration('data_src'),
                'publish_freq': LaunchConfiguration('publish_freq'),
                'output_data_type': LaunchConfiguration('output_type'),
                'frame_id': LaunchConfiguration('frame_id'),
                'user_config_path': LaunchConfiguration('config_file'),
                'cmdline_input_bd_code': LaunchConfiguration('bd_code'),
            }
        ],
    )

    return LaunchDescription([
        config_file_arg,
        frame_id_arg,
        xfer_format_arg,
        multi_topic_arg,
        data_src_arg,
        publish_freq_arg,
        output_type_arg,
        bd_code_arg,
        driver,
    ])
