import math
import unittest

import numpy as np
from bitbots_ball_filter.visibility import point_in_image, validate_camera


class VisibilityTest(unittest.TestCase):
    def setUp(self):
        self.width, self.height = 640, 480
        self.matrix = [400.0, 0.0, 320.0, 0.0, 400.0, 240.0, 0.0, 0.0, 1.0]

    def inside(self, point, border=0.1):
        return point_in_image(point, self.width, self.height, self.matrix, border)

    def test_forward_and_outside_points(self):
        self.assertTrue(self.inside((0, 0, 2)))
        self.assertFalse(self.inside((2, 0, 1)))
        self.assertFalse(self.inside((0, 2, 1)))

    def test_numpy_sensor_arrays_return_builtin_boolean(self):
        for dtype in (np.float32, np.float64):
            matrix = np.array(self.matrix, dtype=dtype)
            for point, expected in [((0, 0, 2), True), ((2, 0, 1), False)]:
                result = point_in_image(np.array(point, dtype=dtype), self.width, self.height, matrix, 0.1)
                self.assertIs(type(result), bool)
                self.assertEqual(result, expected)

    def test_camera_plane_and_behind_camera(self):
        self.assertFalse(self.inside((0, 0, 0)))
        self.assertFalse(self.inside((0, 0, -2)))

    def test_nonfinite_point_is_not_visible(self):
        for point in [(math.nan, 0, 2), (0, math.inf, 2), (0, 0, math.inf)]:
            self.assertFalse(self.inside(point))

    def test_ignored_border(self):
        self.assertTrue(self.inside((-0.75, 0, 1), border=0))
        self.assertFalse(self.inside((-0.75, 0, 1), border=0.1))

    def test_invalid_border_is_not_silently_used(self):
        for border in [-1, 1, math.nan]:
            with self.assertRaises(ValueError):
                self.inside((0, 0, 1), border)

    def test_valid_calibration(self):
        validate_camera(self.width, self.height, self.matrix, "camera_optical")

    def test_unknown_calibration_is_rejected(self):
        for width, height, matrix, frame in [
            (0, self.height, self.matrix, "camera"),
            (self.width, self.height, [0.0] * 9, "camera"),
            (self.width, self.height, self.matrix[:8], "camera"),
            (self.width, self.height, self.matrix, ""),
            (self.width, self.height, [math.nan] + self.matrix[1:], "camera"),
            (self.width, self.height, self.matrix[:6] + [1, 0, 1], "camera"),
        ]:
            with self.assertRaises(ValueError):
                validate_camera(width, height, matrix, frame)
