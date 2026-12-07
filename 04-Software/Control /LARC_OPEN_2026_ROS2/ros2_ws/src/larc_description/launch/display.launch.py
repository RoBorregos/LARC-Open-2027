"""RViz view of the robot model:  ros2 launch larc_description display.launch.py zed_pitch_deg:=40"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("larc_description")
    xacro = PathJoinSubstitution([share, "urdf", "larc_robot.urdf.xacro"])
    desc = ParameterValue(Command(["xacro ", xacro, " zed_pitch_deg:=", LaunchConfiguration("zed_pitch_deg")]),
                          value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("zed_pitch_deg", default_value="45.0"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": desc}]),
        Node(package="joint_state_publisher", executable="joint_state_publisher"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([share, "rviz", "robot.rviz"])]),
    ])
