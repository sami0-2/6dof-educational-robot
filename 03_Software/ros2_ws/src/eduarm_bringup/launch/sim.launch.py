"""Simulate the arm in Gazebo Harmonic with ros2_control.

    ros2 launch eduarm_bringup sim.launch.py               # Gazebo window + RViz
    ros2 launch eduarm_bringup sim.launch.py gui:=false    # physics only (headless)
    ros2 launch eduarm_bringup sim.launch.py rviz:=false
    ros2 launch eduarm_bringup sim.launch.py world:=<path>/eduarm_record.sdf   # + video camera
    ros2 launch eduarm_bringup hanoi.launch.py             # Tower of Hanoi work cell (blocks:=3)

What starts, in order:
  1. Gazebo (empty world, 1 ms physics step) and the /clock bridge to ROS.
  2. robot_state_publisher with the URDF built for Gazebo (hardware:=gazebo).
  3. The arm is spawned into Gazebo; its gz_ros2_control plugin starts the
     controller_manager with config/controllers.yaml.
  4. Then the controllers: joint_state_broadcaster, then arm_controller and
     gripper_controller (the two fingers of the gripper on the flange).
Every node runs on simulation time (use_sim_time), so ROS follows Gazebo's clock.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare('eduarm_description')
    bringup = FindPackageShare('eduarm_bringup')
    controllers = PathJoinSubstitution([bringup, 'config', 'controllers.yaml'])
    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([desc, 'urdf', 'eduarm.urdf.xacro']),
        ' hardware:=gazebo controllers_file:=', controllers,
        ' blocks:=', LaunchConfiguration('blocks')]), value_type=str)
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    world = LaunchConfiguration('world')

    # Gazebo finds the meshes (package://eduarm_description/meshes/...) through
    # GZ_SIM_RESOURCE_PATH, which must contain the folder that holds the package.
    share_parent = os.path.dirname(get_package_share_directory('eduarm_description'))
    gz_launch = PathJoinSubstitution(
        [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])

    def gazebo(args, condition):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_launch),
            launch_arguments={'gz_args': args, 'on_exit_shutdown': 'true'}.items(),
            condition=condition)

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'eduarm'])
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'])
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller', 'gripper_controller'])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('world', default_value='empty.sdf',
                              description='World file (worlds/eduarm_record.sdf adds a video camera)'),
        DeclareLaunchArgument('blocks', default_value='0',
                              description='Loose blocks in the world the gripper can hold (3 in eduarm_hanoi.sdf)'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', share_parent),

        # GUI layout: camera framed on the arm + video recorder (config/gui.config)
        gazebo(['-r -v 1 --gui-config ', PathJoinSubstitution([bringup, 'config', 'gui.config']),
                ' ', world], IfCondition(gui)),
        gazebo(['-r -s -v 1 ', world], UnlessCondition(gui)),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),

        Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
             arguments=['-d', PathJoinSubstitution([desc, 'rviz', 'display.rviz'])],
             parameters=[{'use_sim_time': True}]),
    ])
