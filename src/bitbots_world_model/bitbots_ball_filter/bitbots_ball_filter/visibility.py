"""Pinhole visibility checks independent of ROS and TF."""

import math


def validate_camera(width, height, matrix, frame_id):
    """Reject malformed calibration rather than inventing a field of view."""
    if not frame_id:
        raise ValueError("CameraInfo has no optical frame")
    if width <= 0 or height <= 0 or len(matrix) != 9:
        raise ValueError("CameraInfo has invalid dimensions or matrix size")
    if not all(math.isfinite(value) for value in matrix):
        raise ValueError("CameraInfo matrix contains non-finite values")
    if matrix[0] <= 0 or matrix[4] <= 0:
        raise ValueError("CameraInfo focal lengths must be positive")
    if tuple(matrix[6:9]) != (0.0, 0.0, 1.0):
        raise ValueError("CameraInfo does not describe a supported pinhole projection")


def point_in_image(point, width, height, matrix, border_fraction):
    """Check an optical-frame point against the calibrated image and ignored border."""
    if not 0 <= border_fraction < 1 or not math.isfinite(border_fraction):
        raise ValueError("Ignored image border must be a finite fraction in [0, 1)")
    x, y, z = point
    if not all(math.isfinite(value) for value in point) or z <= 0:
        return False
    u = (matrix[0] * x + matrix[1] * y) / z + matrix[2]
    v = (matrix[3] * x + matrix[4] * y) / z + matrix[5]
    border_x, border_y = width * border_fraction / 2, height * border_fraction / 2
    return bool(border_x < u <= width - border_x and border_y < v <= height - border_y)
