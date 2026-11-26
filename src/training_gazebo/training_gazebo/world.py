"""Compose one classroom world with the Iris from the selected PX4 checkout."""
from pathlib import Path
import xml.etree.ElementTree as ET


def compose_world(px4_root: Path, package_share: Path, output: Path) -> None:
    iris_sdf = px4_root / 'Tools/sitl_gazebo/models/iris/iris.sdf'
    iris = ET.parse(iris_sdf).getroot().find('model')
    if iris is None or iris.find("link[@name='base_link']") is None:
        raise ValueError(f'Expected an Iris base_link in {iris_sdf}')
    iris.set('name', 'iris')
    pose = iris.find('pose')
    if pose is None:
        pose = ET.SubElement(iris, 'pose')
    pose.text = '0 0 0.20 0 0 0'
    models = package_share / 'models'
    payload = ET.parse(models / 'sensor_payload.sdf').getroot().find('model')
    payload.find("plugin[@name='mid360_lidar']/pattern").text = str(models / 'mid360.csv')
    iris.extend(payload)
    classroom = ET.parse(package_share / 'worlds/training.world')
    classroom.getroot().find('world').append(iris)
    classroom.write(output, encoding='utf-8', xml_declaration=True)
