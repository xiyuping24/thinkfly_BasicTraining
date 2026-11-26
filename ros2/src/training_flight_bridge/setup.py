from glob import glob

from setuptools import setup


package_name = "training_flight_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Thinkfly Studio",
    maintainer_email="training@example.org",
    description="Classroom simulator and local PX4 SITL control bridges.",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "classroom_bridge = training_flight_bridge.classroom_bridge:main",
            "sitl_bridge = training_flight_bridge.sitl_bridge:main",
        ]
    },
)
