import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    launch_dir = os.path.join(pkg_dir, 'launch')

    # git clone 후 cp로 옮겨 둔 파일들 (README 실행 방법 참고)
    map_path = os.path.expanduser('~/robot_navigation/colcon_ws/map/final_map.yaml')
    rviz_path = os.path.expanduser('~/robot_navigation/colcon_ws/rviz/final_config.rviz')

    slam = LaunchConfiguration('slam')
    map_yaml_file = LaunchConfiguration('map')

    declare_slam_cmd = DeclareLaunchArgument(
        'slam', default_value='False',
        description='True: 맵핑(SLAM), False: 저장한 지도로 자율주행(AMCL)')

    declare_map_cmd = DeclareLaunchArgument(
        'map', default_value=map_path,
        description='자율주행에 사용할 map yaml 경로')

    # 1. ESP32와 Wi-Fi(UDP)로 통신하는 micro-ROS Agent
    #    ESP32의 /scan, /odom을 ROS2로 넘기고, Nav2의 /cmd_vel을 ESP32로 보낸다
    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['udp4', '--port', '8888'],
        output='screen',
    )

    # 2. URDF 정적 TF: base_footprint -> base_link -> base_scan
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'pcb_robot_state_publisher.launch.py')))

    # 3. /odom -> 동적 TF: odom -> base_footprint
    odom_dynamic_tf = Node(
        package='final_project',
        executable='odom_dynamic_tf',
        output='screen',
    )

    # 4. Nav2 (slam:=False면 map_server + AMCL, slam:=True면 slam_toolbox)
    nav_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'nav_bringup_final.launch.py')),
        launch_arguments={
            'slam': slam,
            'map': map_yaml_file,
            'use_sim_time': 'False',
        }.items(),
    )

    # 5. RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_path],
        output='screen',
    )

    return LaunchDescription([
        declare_slam_cmd,
        declare_map_cmd,
        micro_ros_agent,
        robot_state_publisher,
        odom_dynamic_tf,
        nav_bringup,
        rviz,
    ])
