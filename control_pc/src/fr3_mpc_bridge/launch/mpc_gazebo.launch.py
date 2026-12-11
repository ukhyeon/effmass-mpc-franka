# Design memo (public repo, 2026-12)
# Role: Gazebo launch of the bridge for tests (copy of the franka_ros2 example launch).
# In/out: -
# Why: bridge tests without the robot.
# 복사본: franka_gazebo_bringup/launch/gazebo_franka_arm_example_controller.launch.py (franka_ros2 2.7.1)
# 바꾼 것:
#   - 로봇 설명 xacro를 fr3_mpc_bridge/urdf/fr3_mpc.gazebo.xacro 로 (컨트롤러 설정 파일을 인자로 받음)
#   - controllers_yaml 인자 추가 (강성/감쇠 비교 시험 때 파일만 바꿔 끼움)
#   - 기본값: controller=mpc_target_controller, rviz=false, gz_args=화면 없이(-s) 실행
#   - 그리퍼(load_gripper) 인자 제거 (팔만 씀)
#   - Gazebo 시계를 /clock 으로 내보내는 ros_gz_bridge 추가
# 이 launch는 Gazebo 시뮬레이션만 띄운다. 실제 로봇에 접속하는 부분이 없다.
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def robot_nodes(context: LaunchContext):
    controllers_yaml = LaunchConfiguration('controllers_yaml').perform(context)
    controller = LaunchConfiguration('controller').perform(context)

    xacro_file = os.path.join(get_package_share_directory('fr3_mpc_bridge'),
                              'urdf', 'fr3_mpc.gazebo.xacro')
    robot_description = xacro.process_file(
        xacro_file,
        mappings={
            'robot_type': 'fr3',
            'hand': 'false',
            'gazebo': 'true',
            'gazebo_effort': 'true',   # effort(토크) 명령 + 중력 보상 하드웨어 사용
            'controllers_yaml': controllers_yaml,
        },
    ).toxml()

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               name='robot_state_publisher', output='both',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', '/robot_description'], output='screen')

    controllers = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', controller, '--controller-manager-timeout', '60'],
        parameters=[controllers_yaml],
        output='screen')

    return [rsp, spawn,
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers]))]


def generate_launch_description():
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join([
        os.path.dirname(get_package_share_directory('franka_description')),
        get_package_share_directory('franka_gazebo_bringup')])

    default_yaml = PathJoinSubstitution(
        [FindPackageShare('fr3_mpc_bridge'), 'config', 'mpc_gazebo_controllers.yaml'])

    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items())

    rviz_file = os.path.join(get_package_share_directory('franka_description'),
                             'rviz', 'visualize_franka.rviz')
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2',
                arguments=['--display-config', rviz_file, '-f', 'world'],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')))

    # Gazebo 시뮬레이션 시계를 ROS /clock 으로 내보냄 (원본 launch에는 없음).
    # 시험 노드가 컨트롤러와 같은 시계(시뮬레이션 시간)를 쓰게 하기 위함.
    clock_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
                        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='mpc_target_controller'),
        DeclareLaunchArgument('controllers_yaml', default_value=default_yaml,
                              description='컨트롤러 설정 파일 (강성/감쇠 등)'),
        DeclareLaunchArgument('gz_args', default_value='-s -r --headless-rendering empty.sdf',
                              description='화면을 보려면 "-r empty.sdf"'),
        DeclareLaunchArgument('rviz', default_value='false'),
        gazebo,
        clock_bridge,
        OpaqueFunction(function=robot_nodes),
        rviz,
        RegisterEventHandler(OnShutdown(on_shutdown=[
            ExecuteProcess(cmd=['pkill', '-SIGINT', 'ruby'], name='gz_sim_graceful_shutdown')])),
    ])
