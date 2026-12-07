from setuptools import setup

package_name = "larc_sim"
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
    description="MuJoCo simulator node publishing the same topics as the real robot (+ /clock, ground truth).",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "mujoco_sim_node = larc_sim.mujoco_sim_node:main",
    ]},
)
