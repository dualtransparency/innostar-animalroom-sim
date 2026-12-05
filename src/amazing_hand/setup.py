from setuptools import find_packages, setup

package_name = "amazing_hand"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/amazing_hand.launch.py"]),
        ("share/" + package_name + "/config", ["config/amazing_hand.yaml"]),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="svtrobo",
    maintainer_email="svtrobo@todo.todo",
    description="AmazingHand ROS2 driver with cmd and joint feedback topics",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "amazing_hand_node = amazing_hand.amazing_hand_node:main",
            "amazing_hand_demo_both = amazing_hand.demo_both:main",
        ],
    },
)
