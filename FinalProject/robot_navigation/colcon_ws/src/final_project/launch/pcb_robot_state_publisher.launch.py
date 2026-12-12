import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # URDF 파일을 읽어서 robot_description으로 넘긴다
    urdf_path = os.path.join(
        get_package_share_directory('final_project'), 'urdf', 'pcb_robot.urdf')

    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    # 바퀴 joint가 모두 fixed라서 joint_state_publisher 없이
    # base_footprint -> base_link -> base_scan 등 정적 TF를 전부 발행한다
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )

    return LaunchDescription([robot_state_publisher])
