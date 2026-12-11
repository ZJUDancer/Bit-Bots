import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def test_simulation_uses_official_robot_state_publisher_frequency():
    def read_launch(package: str, name: str) -> ET.Element:
        return ET.parse(Path(get_package_share_directory(package)) / "launch" / name).getroot()

    official = read_launch("bitbots_robot_description", "load_robot_description.launch")
    official_node = official.find("./node[@pkg='robot_state_publisher']")
    assert official_node is not None
    frequency = official_node.find("./param[@name='publish_frequency']")
    assert frequency is not None
    assert float(frequency.attrib["value"]) == 100.0

    simulation = read_launch("bitbots_macao_vision", "piplus_motion_vision.launch")
    assert simulation.find(".//node[@pkg='robot_state_publisher']") is None
    include = simulation.find(
        "./include[@file='$(find-pkg-share bitbots_robot_description)/launch/load_robot_description.launch']"
    )
    assert include is not None
    assert include.attrib["if"] == "$(var publish_robot_description)"
    assert {arg.attrib["name"]: arg.attrib["value"] for arg in include.findall("arg")} == {
        "sim": "true",
        "left_eye_frame": "dancer_camera_optical_frame",
        "load_calibration": "false",
    }
