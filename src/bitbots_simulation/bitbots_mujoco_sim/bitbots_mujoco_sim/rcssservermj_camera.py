"""Read the native PiPlus calibration used by the paired server model."""

import math
from xml.etree import ElementTree


def native_camera_intrinsics(model_path):
    camera = ElementTree.parse(model_path).find(".//body[@name='camera_link']/camera[@name='head_camera']")
    if camera is None:
        raise ValueError("Native PiPlus head_camera is required for symbolic CameraInfo")
    width, height = map(int, camera.attrib["resolution"].split())
    fx, fy = map(float, camera.attrib["focalpixel"].split())
    # MuJoCo defaults to a centered principal point. Refuse unhandled offsets.
    if "principalpixel" in camera.attrib or "principal" in camera.attrib:
        raise ValueError("Offset camera principal point requires an explicit calibration conversion")
    if min(width, height, fx, fy) <= 0 or not all(map(math.isfinite, (fx, fy))):
        raise ValueError("Invalid native PiPlus camera calibration")
    return width, height, fx, fy, (width - 1) / 2, (height - 1) / 2
