import math

import mujoco
import numpy as np
import pytest
from bitbots_mujoco_sim.rcssservermj_placement import InitialPlacement
from bitbots_mujoco_sim.rcssservermj_protocol import MotionPerception, ProtocolError, initial_beam_message


def packet(phase, state="initial", xyz=None):
    text = f"(time (now 1))(GS (gp {phase})(s {state})(TI (n Blue))(TI (n Red)))"
    if xyz is not None:
        text += f"(pos (n torso_pos)(p {xyz[0]} {xyz[1]} 0.385))"
    return text


def sample(t, yaw=0):
    q = np.empty(4)
    mujoco.mju_axisAngle2Quat(q, np.array([0.0, 0.0, 1.0]), yaw)
    return MotionPerception(t, {}, tuple(q), (0.0, 0.0, 0.0), (0.0, 0.0, 9.81))


@pytest.mark.parametrize(
    "team,first,second",
    [
        ("Blue", (-2.0, 1.0, -math.pi / 2), (2.0, -1.0, math.pi / 2)),
        ("Red", (2.0, -1.0, math.pi / 2), (-2.0, 1.0, -math.pi / 2)),
    ],
)
def test_each_half_beams_once_and_confirms_its_world_pose(team, first, second):
    placement = InitialPlacement(team, [-2.0, 1.0, -90.0])
    for i, (phase, pose) in enumerate(zip(("first_half", "second_half"), (first, second), strict=True)):
        time = (i + 1) * 1_000_000_000
        update = placement.update(packet(phase), sample(time))
        assert update.phase_changed and update.waiting and update.beam.startswith("(beam")
        assert placement.update(packet(phase, xyz=pose), sample(time, pose[2])).waiting
        confirmed = placement.update(packet(phase, xyz=pose), sample(time + 20_000_000, pose[2]))
        assert confirmed.confirmed and not confirmed.waiting
        assert not placement.update(packet(phase, "ready"), sample(time + 40_000_000)).beam


def test_wrong_pose_never_confirms_and_active_match_never_beams():
    p = InitialPlacement("Blue", [-2.0, 1.0, -90.0])
    assert p.update(packet("first_half"), sample(1)).beam
    assert p.update(packet("first_half", xyz=[9.0, 4.0]), sample(20_000_001)).waiting
    with pytest.raises(ProtocolError, match="before"):
        p.update(packet("first_half", "ready"), sample(40_000_001))
    p = InitialPlacement("Blue", [-2.0, 1.0, -90.0])
    with pytest.raises(ProtocolError, match="Initial"):
        p.update(packet("second_half", "playing"), sample(1))


def test_second_half_yaw_is_rotated_only_by_server():
    assert initial_beam_message(packet("second_half"), [-2.0, 1.0, -90.0], team="Blue") == "(beam -2 -1 -90)"
    assert initial_beam_message(packet("second_half"), [-2.0, 1.0, -90.0], team="Red") == "(beam -2 1 -90)"
