"""Full stack against the MuJoCo sim (headless):

    ros2 launch larc_bringup sim.launch.py seed:=3 autostart:=true webui:=true
    MUJOCO_GL=egl (GPU) | osmesa (CPU; use real_time_factor:=0.3 detector:=classical)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from larc_bringup import config_path, zed_xacro_args


def generate_launch_description():
    cfg = config_path("robot.yaml")            # a WebUI-saved copy in $LARC_CONFIG_DIR wins
    sorting = config_path("sorting.yaml")
    calib = config_path("calibration.yaml")
    xacro = os.path.join(get_package_share_directory("larc_description"), "urdf", "larc_robot.urdf.xacro")
    sim_time = {"use_sim_time": True}
    args = [
        DeclareLaunchArgument("seed", default_value="3"),
        DeclareLaunchArgument("robot", default_value="full"),
        DeclareLaunchArgument("detector", default_value="ai"),
        DeclareLaunchArgument("backend", default_value="auto"),
        DeclareLaunchArgument("autostart", default_value="false"),
        DeclareLaunchArgument("real_time_factor", default_value="1.0"),
        DeclareLaunchArgument("zed_hz", default_value="15.0"),
        DeclareLaunchArgument("webui", default_value="true"),
        DeclareLaunchArgument("webui_port", default_value="8080"),
        DeclareLaunchArgument("rsp", default_value="true", description="robot_state_publisher"),
    ]
    zed_args = zed_xacro_args(cfg)           # ZED mount from robot.yaml (centre, yaw 180 = rear)
    nodes = [
        Node(package="larc_sim", executable="mujoco_sim_node", name="mujoco_sim", output="screen",
             parameters=[cfg, {"seed": ParameterValue(LC("seed"), value_type=int), "robot": LC("robot"),
                               "real_time_factor": ParameterValue(LC("real_time_factor"), value_type=float),
                               "zed_hz": ParameterValue(LC("zed_hz"), value_type=float)}]),
        Node(package="larc_nodes", executable="localization_node", name="localization", output="screen",
             parameters=[cfg, sim_time]),
        Node(package="larc_nodes", executable="vision_node", name="vision", output="screen",
             parameters=[cfg, sim_time, {"detector": LC("detector"), "backend": LC("backend")}]),
        Node(package="larc_nodes", executable="mission_node", name="mission", output="screen",
             parameters=[cfg, sim_time, {"sorting_file": sorting,
                                         "autostart": ParameterValue(LC("autostart"), value_type=bool)}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", condition=IfCondition(LC("rsp")),
             parameters=[sim_time, {"robot_description": ParameterValue(
                 Command(["xacro ", xacro, *zed_args]), value_type=str)}]),
        Node(package="larc_webui", executable="webui", name="webui", output="screen",
             condition=IfCondition(LC("webui")),
             parameters=[sim_time, {"port": ParameterValue(LC("webui_port"), value_type=int), "mode": "sim",
                                    "config_file": cfg, "sorting_file": sorting,
                                    "calibration_file": calib}]),
    ]
    return LaunchDescription(args + nodes)
