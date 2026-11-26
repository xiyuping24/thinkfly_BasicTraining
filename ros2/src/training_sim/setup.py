from glob import glob
from setuptools import setup

setup(name="training_sim", version="0.1.0", packages=["training_sim"],
      data_files=[("share/ament_index/resource_index/packages", ["resource/training_sim"]),
                  ("share/training_sim", ["package.xml"]),
                  ("share/training_sim/launch", glob("launch/*.launch.py"))],
      entry_points={"console_scripts": [
          "classroom = training_sim.classroom:main",
          "observer = training_sim.observer:main",
          "sitl_gateway = training_sim.gateway:main",
      ]})
