from pathlib import Path

import pytest
from bitbots_mujoco_sim.rcssservermj_camera import native_camera_intrinsics


def test_symbolic_intrinsics_are_read_from_the_native_camera():
    model = Path(__file__).parents[1] / "xml/pi_plus.xml"
    width, height, fx, fy, cx, cy = native_camera_intrinsics(model)
    assert (width, height) == (672, 376)
    assert (fx, fy) == pytest.approx((362.6533508300781, 362.6533508300781))
    assert (cx, cy) == (335.5, 187.5)
