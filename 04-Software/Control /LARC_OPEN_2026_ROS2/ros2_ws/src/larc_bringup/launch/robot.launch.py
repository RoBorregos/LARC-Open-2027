"""Real robot on the Jetson Orin Nano:

    ros2 launch larc_bringup robot.launch.py port:=/dev/teensy zed:=true

ZED 2: the stereolabs zed_wrapper (zed:=true includes zed_camera.launch.py, camera_model zed2,
grab_resolution VGA, 15 FPS, config/zed_overrides.yaml) publishes /zed/zed_node/...; the nodes below are
remapped onto it. The ZED mount (rear, level, yaw 180) comes from robot.yaml localization.cam_*.
C920s: any V4L2 publisher (usb_cam / v4l2_camera) on /camera/separator/image_raw and
/camera/benefits/image_raw (cams:=true starts two v4l2_camera nodes on /dev/video_sep and /dev/video_ben,
udev rules in docs/HARDWARE_MAP.md).
zed_source:=usb2 (default) runs the ZED without its SDK, for a camera that only links at USB 2:
zed_imu_node reads the IMU from the sensor MCU over USB HID (/zed/imu_hid/data) and zed_uvc_node publishes
the left image as a UVC webcam, rectified with the factory calibration (/zed/uvc/left/image_rect_color).
No depth and no /zed/pose (ZED position calibration) in this mode, and the zed_wrapper is not started.
zed_source:=sdk is the zed_wrapper setup above (camera on USB 3).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from larc_bringup import config_path, zed_xacro_args

ZED_TOPICS = {   # what the larc nodes read, per zed_source
    "sdk": {"image": "/zed/zed_node/left/image_rect_color", "imu": "/zed/zed_node/imu/data"},
    "usb2": {"image": "/zed/uvc/left/image_rect_color", "imu": "/zed/imu_hid/data"},
}


def zed_remap(zed_source):
    """/zed/left/image_raw and /imu/zed from the wrapper (sdk) or zed_uvc_node / zed_imu_node (usb2)."""
    def topic(kind):
        return PythonExpression([repr({k: v[kind] for k, v in ZED_TOPICS.items()}), "['", zed_source, "']"])
    return [("/zed/left/image_raw", topic("image")), ("/imu/zed", topic("imu")),
            ("/zed/pose", "/zed/zed_node/pose")]   # ZED SDK positional tracking (ZED position calibration)


def is_source(name):
    return PythonExpression(["'", LC("zed"), "'.lower() == 'true' and '", LC("zed_source"), f"' == '{name}'"])


def generate_launch_description():
    cfg = config_path("robot.yaml")            # a WebUI-saved copy in $LARC_CONFIG_DIR wins
    sorting = config_path("sorting.yaml")
    calib = config_path("calibration.yaml")
    xacro = os.path.join(get_package_share_directory("larc_description"), "urdf", "larc_robot.urdf.xacro")
    args = [DeclareLaunchArgument("port", default_value="/dev/teensy"),
            DeclareLaunchArgument("zed", default_value="true"),
            DeclareLaunchArgument("cams", default_value="false"),
            DeclareLaunchArgument("zed_source", default_value="usb2", choices=list(ZED_TOPICS)),
            DeclareLaunchArgument("webui", default_value="true")]
    zed_args = zed_xacro_args(cfg)           # ZED mount from robot.yaml (centre, yaw 180 = rear)
    remap = zed_remap(LC("zed_source"))
    items = [Node(package="larc_nodes", executable="zed_imu_node", name="zed_imu", output="screen",
                  parameters=[cfg], condition=IfCondition(is_source("usb2"))),
             Node(package="larc_nodes", executable="zed_uvc_node", name="zed_uvc", output="screen",
                  parameters=[cfg], condition=IfCondition(is_source("usb2")))]
    try:
        zed_share = get_package_share_directory("zed_wrapper")
        items.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(zed_share, "launch", "zed_camera.launch.py")),
            launch_arguments={"camera_model": "zed2", "camera_name": "zed", "publish_tf": "false",
                              "grab_resolution": "VGA", "grab_frame_rate": "15",
                              # pos_tracking.floor_alignment: the tracked pose's z is the height above the floor
                              "ros_params_override_path": config_path("zed_overrides.yaml")}.items(),
            condition=IfCondition(is_source("sdk"))))
    except Exception:   # noqa: BLE001 - zed_wrapper not installed (dev PC / CI)
        pass
    items += [
        Node(package="larc_nodes", executable="teensy_bridge", name="teensy_bridge", output="screen",
             parameters=[cfg, {"port": LC("port")}]),
        Node(package="larc_nodes", executable="localization_node", name="localization", output="screen",
             parameters=[cfg], remappings=remap),
        Node(package="larc_nodes", executable="vision_node", name="vision", output="screen",
             parameters=[cfg], remappings=remap),
        Node(package="larc_nodes", executable="mission_node", name="mission", output="screen",
             parameters=[cfg, {"sorting_file": sorting}], remappings=remap),
        Node(package="v4l2_camera", executable="v4l2_camera_node", name="cam_separator", condition=IfCondition(LC("cams")),
             parameters=[{"video_device": "/dev/video_sep", "image_size": [320, 240]}],
             remappings=[("image_raw", "/camera/separator/image_raw")]),
        Node(package="v4l2_camera", executable="v4l2_camera_node", name="cam_benefits", condition=IfCondition(LC("cams")),
             parameters=[{"video_device": "/dev/video_ben", "image_size": [320, 240]}],
             remappings=[("image_raw", "/camera/benefits/image_raw")]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(
                 Command(["xacro ", xacro, *zed_args]), value_type=str)}]),
        Node(package="larc_webui", executable="webui", name="webui", output="screen", condition=IfCondition(LC("webui")),
             parameters=[{"mode": "robot", "config_file": cfg, "sorting_file": sorting,
                          "calibration_file": calib}], remappings=remap),
    ]
    return LaunchDescription(args + items)
