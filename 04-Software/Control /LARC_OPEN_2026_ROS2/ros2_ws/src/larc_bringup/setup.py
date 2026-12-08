from glob import glob

from setuptools import setup

package_name = "larc_bringup"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"]),
                ("share/" + package_name + "/launch", glob("launch/*.py")),
                ("share/" + package_name + "/config", glob("config/*.yaml")),
                ("share/" + package_name + "/scripts", glob("scripts/*.sh"))],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="LARC OPEN 2026 team",
    maintainer_email="larc@example.com",
    description="LARC OPEN 2026 bringup",
    license="MIT",
    entry_points={"console_scripts": ["e2e_check = larc_bringup.e2e_check:main"]},
)
