from setuptools import setup

package_name = "larc_nodes"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="LARC OPEN 2026 team",
    maintainer_email="larc@example.com",
    description="ROS 2 nodes of the LARC OPEN 2026 robot: localization EKF, AI vision, mission, Teensy bridge.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "localization_node = larc_nodes.localization_node:main",
        "vision_node = larc_nodes.vision_node:main",
        "mission_node = larc_nodes.mission_node:main",
        "teensy_bridge = larc_nodes.teensy_bridge:main",
        "zed_imu_node = larc_nodes.zed_imu_node:main",
        "zed_uvc_node = larc_nodes.zed_uvc_node:main",
    ]},
)
