"""RViz view of WLR-01 with joint sliders. ros2 launch wlr01_description display.launch.py [gui:=true] [rviz:=true]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NOMINAL = {'left_hip_joint': 0.8278, 'left_knee_joint': 1.6556, 'right_hip_joint': 0.8278, 'right_knee_joint': 1.6556}


def generate_launch_description():
    pkg = FindPackageShare('wlr01_description')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'wlr01.urdf.xacro'])
    description = ParameterValue(Command(['xacro ', xacro_file, ' use_ros2_control:=false']), value_type=str)
    gui, rviz = LaunchConfiguration('gui'), LaunchConfiguration('rviz')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='joint_state_publisher_gui sliders'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[{'zeros': NOMINAL}], condition=IfCondition(gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[{'zeros': NOMINAL}], condition=UnlessCondition(gui)),
        Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'wlr01.rviz'])],
             condition=IfCondition(rviz)),
    ])
