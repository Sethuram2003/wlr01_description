"""ros2_control with mock hardware (or Isaac Sim topics) + controllers + RViz.
ros2 launch wlr01_description mock_control.launch.py [mode:=mock|isaac] [rviz:=true]
Then e.g.:  ros2 topic pub --once /leg_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.6, 1.2, 0.6, 1.2]}"
            ros2 topic pub --once /wheel_velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [2.0, 2.0]}"
Written for ROS 2 Jazzy (controller_manager reads /robot_description)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('wlr01_description')
    mode = LaunchConfiguration('mode')
    description = ParameterValue(Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'wlr01.urdf.xacro']),
                                          ' use_ros2_control:=true ros2_control_mode:=', mode]), value_type=str)
    controllers = PathJoinSubstitution([pkg, 'config', 'ros2_controllers.yaml'])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', arguments=[name, '--controller-manager', '/controller_manager'])

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', description='mock | isaac'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': description}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[controllers],
             remappings=[('~/robot_description', '/robot_description')], output='screen'),
        spawner('joint_state_broadcaster'),
        spawner('leg_position_controller'),
        spawner('wheel_velocity_controller'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'wlr01.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
