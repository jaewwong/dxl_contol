from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_file = "/home/jaewoong/go2_ws/src/dxl_control/config/dxl_config.yaml"

    dxl_node = Node(
        package='dxl_control',
        executable='dxl_node',
        name='dxl_node',
        output='screen',
        parameters=[config_file]
    )

    dxl_controller = Node(
        package='dxl_control',
        executable='dxl_controller',
        name='dxl_controller',
        output='screen'
    )

    control_logic_node = Node(
        package='dxl_control',
        executable='control_logic_node',
        name='control_logic_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        dxl_node,
        dxl_controller,
        control_logic_node
    ])