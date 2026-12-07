from setuptools import setup

package_name = "larc_webui"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    package_data={package_name: ["static/*"]},
    include_package_data=True,
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"])],
    install_requires=["setuptools", "fastapi", "uvicorn", "pyyaml"],
    zip_safe=False,
    maintainer="LARC OPEN 2026 team",
    maintainer_email="larc@example.com",
    description="WebUI for the LARC OPEN 2026 robot: field map, live AI video, mission control, component tests and calibration.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["webui = larc_webui.server:main"]},
)
