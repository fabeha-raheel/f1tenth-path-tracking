from glob import glob

from setuptools import find_packages, setup

package_name = "tracking_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="fabeha-raheel",
    maintainer_email="101621636+fabeha-raheel@users.noreply.github.com",
    description="ROS 2 nodes for F1TENTH path-tracking controllers (LQR, LQG, pure pursuit, Stanley).",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lqr_node = tracking_ros.lqr_node:main",
            "lqg_node = tracking_ros.lqg_node:main",
            "pure_pursuit_node = tracking_ros.pure_pursuit_node:main",
            "stanley_node = tracking_ros.stanley_node:main",
        ],
    },
)
