from glob import glob
from setuptools import find_packages, setup

package_name = "wit_gazebo"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/urdf", glob("urdf/*.xacro")),
        ("share/" + package_name + "/worlds", glob("worlds/*")),
        ("share/" + package_name + "/media", glob("media/*")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "motor_bridge = wit_gazebo.motor_bridge_node:main",
            "wait_and_exec = wit_gazebo.wait_and_exec:main",
        ]
    },
)
