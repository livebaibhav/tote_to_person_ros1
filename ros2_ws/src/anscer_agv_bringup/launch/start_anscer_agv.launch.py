import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    lower_level_controller_dir = get_package_share_directory('lower_level_controller')
    reader_modules_dir = get_package_share_directory('reader_modules')
    twist_mux_dir = get_package_share_directory('twist_mux')
    anscer_description_dir = get_package_share_directory('anscer_description')
    graph_server_dir = get_package_share_directory('graph_server')
    qr_mission_scheduler_dir = get_package_share_directory('qr_mission_scheduler')
    tag_monitor_dir = get_package_share_directory('tag_monitor')
    power_control_dir = get_package_share_directory('power_control')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(lower_level_controller_dir, 'launch', 'lower_level_controller.launch.py'))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(reader_modules_dir, 'launch', 'pgv_reader.launch.py'))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(twist_mux_dir, 'launch', 'twist_mux.launch.py'))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(anscer_description_dir, 'launch', 'anscer_description.launch.py'))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(graph_server_dir, 'launch', 'graph_server.launch.py')),
            launch_arguments={'graph_file': os.path.join(graph_server_dir, 'graphs', 'default.graphml')}.items()
        ),
        Node(
            package='global_path_graph_planner',
            executable='path_graph_planner_node',
            name='global_planner'
        ),
        Node(
            package='robot_pose_publisher',
            executable='robot_pose_publisher',
            name='robot_pose_publisher'
        ),
        Node(
            package='qr_mission_scheduler',
            executable='qr_mission_scheduler_server',
            name='mission_server'
        ),
        Node(
            package='qr_navigation',
            executable='qr_navigation_node',
            name='qr_navigation_node'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(qr_mission_scheduler_dir, 'launch', 'qr_mission_scheduler.launch.py'))
        ),
        Node(
            package='wms_data',
            executable='sql1.py',
            name='wms'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tag_monitor_dir, 'launch', 'tag_monitor.launch.py'))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(power_control_dir, 'launch', 'power_control.launch.py'))
        ),
    ])
