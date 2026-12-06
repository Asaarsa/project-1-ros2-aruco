from setuptools import find_packages, setup
from glob import glob

package_name = "my_robot_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch",
            glob("launch/*.py")),
        ("share/" + package_name + "/urdf",
            glob("urdf/*")),
        ("share/" + package_name + "/config",
            glob("config/*")),
        ("share/" + package_name + "/behavior_trees",
            glob("behavior_trees/*")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/worlds/textures", glob("worlds/textures/*")),
        ("share/" + package_name + "/srdf",
            glob("srdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rianda-galang-samudera",
    maintainer_email="rianda-galang-samudera@todo.todo",
    description="TODO: Package description",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "publisher_node = my_robot_pkg.publisher_node:main",
            "subscriber_node = my_robot_pkg.subscriber_node:main",
            "service_node = my_robot_pkg.service_node:main",
            "client_node = my_robot_pkg.client_node:main",
            "action_server_node = my_robot_pkg.action_server_node:main",
            "action_client_node = my_robot_pkg.action_client_node:main",
            "sensor_node = my_robot_pkg.sensor_node:main",
            "odom_tf_broadcaster = my_robot_pkg.odom_tf_broadcaster:main",
            "fake_joint_states = my_robot_pkg.fake_joint_states:main",
            "moveit_arm_controller = my_robot_pkg.moveit_arm_controller:main",
                "object_follower = my_robot_pkg.object_follower:main",
            "overhead_view = my_robot_pkg.overhead_view:main",
            "aruco_detector = my_robot_pkg.aruco_detector:main",
            ],
    },
)
