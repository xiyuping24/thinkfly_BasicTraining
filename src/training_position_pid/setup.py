from glob import glob

from setuptools import setup


package_name = "training_position_pid"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Thinkfly Studio",
    maintainer_email="training@example.org",
    description="Map-frame position PID and waypoint tracking.",
    license="BSD",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "path_tracker = training_position_pid.path_tracker:main",
        ]
    },
)
