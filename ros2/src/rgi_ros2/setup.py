from setuptools import setup

package_name = "rgi_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/rgi_node.launch.py"]),
        ("share/" + package_name + "/config", ["config/rgi.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DH-RGI-SDK",
    maintainer_email="dev@example.com",
    description="ROS 2 driver node for DH-Robotics RGI grippers",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "rgi_ros2_node = rgi_ros2.node:main",
        ],
    },
)
