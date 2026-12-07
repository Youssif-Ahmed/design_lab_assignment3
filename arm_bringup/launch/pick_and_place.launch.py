"""Lab 3: Gazebo + ros2_control (arm + gripper) + RViz2 + PickAndPlace action server."""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    desc_share = get_package_share_directory('arm_description')
    bring_share = get_package_share_directory('arm_bringup')
    gz_share = get_package_share_directory('ros_gz_sim')

    xacro = os.path.join(desc_share, 'urdf', 'arm_lab3.urdf.xacro')
    controllers = os.path.join(bring_share, 'config', 'controllers_lab3.yaml')
    world = os.path.join(bring_share, 'worlds', 'arm_world.sdf')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro,
                 ' controllers_file:=', controllers]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'arm', '-z', '0.0'])

    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    # --param-file: newer ros2_control does not pass the plugin's yaml to the controllers
    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--param-file', controllers])
    jsb = spawner('joint_state_broadcaster')
    arm = spawner('arm_controller')
    gripper = spawner('gripper_controller')

    rviz = Node(package='rviz2', executable='rviz2', parameters=[{'use_sim_time': True}],
                arguments=['-d', os.path.join(desc_share, 'rviz', 'arm.rviz')])

    server = Node(package='arm_control', executable='pick_and_place_server', output='screen',
                  parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        gz, rsp, clock, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, gripper])),
        rviz,
        TimerAction(period=5.0, actions=[server]),   # let Gazebo start first
    ])
