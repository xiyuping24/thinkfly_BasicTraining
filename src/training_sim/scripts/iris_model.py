#!/usr/bin/env python3
"""Attach the simulated Mid360 to the Iris supplied by the selected PX4 checkout."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from catkin.find_in_workspaces import find_in_workspaces

def main():
    px4_root, package = map(Path, sys.argv[1:])
    model_dir = package / "models" / "training_mid360"
    iris = ET.parse(px4_root / "Tools/sitl_gazebo/models/iris/iris.sdf")
    sensor = ET.parse(model_dir / "mid360.sdf").find("model/link")
    sensor.set("name", "mid360_link")
    sensor.find("pose").text = "0 0 0.10 0 0 0"
    ray_plugin = sensor.find("sensor[@type='ray']/plugin")
    libraries = find_in_workspaces(["lib"], path="liblivox_laser_simulation.so", first_match_only=True)
    if not libraries:
        raise RuntimeError("Build the Mid360 Gazebo plugin and source the workspace")
    ray_plugin.set("filename", libraries[0])
    ray_plugin.find("csv_file_name").text = str(model_dir / "mid360.csv")
    model = iris.find("model")
    model.append(sensor)
    joint = ET.SubElement(model, "joint", name="mid360_joint", type="fixed")
    ET.SubElement(joint, "parent").text = "base_link"
    ET.SubElement(joint, "child").text = "mid360_link"
    print(ET.tostring(iris.getroot(), encoding="unicode"))

if __name__ == "__main__":
    main()
