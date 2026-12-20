"""Show the arm in RViz, moved by joint sliders.

    ros2 launch eduarm_description display.launch.py            # with the slider window
    ros2 launch eduarm_description display.launch.py gui:=false # joints held at 0

Starts robot_state_publisher (URDF -> TF), a joint state publisher and RViz.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('eduarm_description')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'eduarm.urdf.xacro'])
    rviz_file = PathJoinSubstitution([pkg, 'rviz', 'display.rviz'])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the joint slider window'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(gui)),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]),
    ])
