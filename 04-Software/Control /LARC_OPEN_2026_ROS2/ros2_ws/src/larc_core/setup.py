from setuptools import find_packages, setup

package_name = "larc_core"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["weights/*.onnx", "weights/*.pt", "example_round.json"]},
    include_package_data=True,
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy", "opencv-python", "pyyaml"],
    zip_safe=False,
    maintainer="LARC OPEN 2026 team",
    maintainer_email="larc@example.com",
    description="LARC OPEN 2026 robot core (ROS-free): EKF, AI perception, mission, protocol, sim",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "larc_pipeline = larc_core.pipeline:main",
    ]},
)
