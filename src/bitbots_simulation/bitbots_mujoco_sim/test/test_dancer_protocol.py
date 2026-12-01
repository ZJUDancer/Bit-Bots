import math

import pytest
from bitbots_mujoco_sim.dancer_protocol import (
    JOINT_NAMES,
    RGBD_HEADER,
    SHOULDER_PITCH_TURNS,
    head_yaw_action,
    joint_actions,
    parse_perception,
    parse_rgbd,
    receive_frame,
)

SENSORS = (
    "q_llj1 q_llj2 q_llj3 q_llj4 q_llj5 q_llj6 "
    "q_rlj1 q_rlj2 q_rlj3 q_rlj4 q_rlj5 q_rlj6 "
    "q_laj1 q_laj2 q_laj3 q_laj4 q_raj1 q_raj2 q_raj3 q_raj4 "
    "q_hj1 q_hj2 q_tj1"
).split()


@pytest.fixture
def perception_frame():
    joints = "".join(f"(HJ (n {sensor})(ax -180)(vx 90)(tau 2))" for sensor in SENSORS)
    return (
        "(time (now 1.02))"
        "(quat (n torso_quat) (q 0.707 0.707 0 0))"
        "(GYR (n torso_gyro) (rt 180 0 -90))"
        "(ACC (n torso_acc) (a 0 0 9.81))"
        f"{joints}(See (ball (pol 2 0 1)))"
    ).encode()


def test_converts_piplus_frame(perception_frame):
    perception = parse_perception(perception_frame)
    assert (perception.sec, perception.nanosec) == (1, 20_000_000)
    assert len(perception.position) == len(JOINT_NAMES) == 22
    assert len(set(JOINT_NAMES)) == 22
    hip = JOINT_NAMES.index("r_hip_pitch_joint")
    assert perception.position[hip] == pytest.approx(math.pi)
    assert perception.velocity[hip] == pytest.approx(-math.pi / 2)
    assert perception.effort[hip] == -2
    shoulder = JOINT_NAMES.index("l_shoulder_pitch_joint")
    assert perception.position[shoulder] == pytest.approx(math.pi - 1.5708)
    assert perception.orientation == pytest.approx((math.sqrt(0.5), math.sqrt(0.5), 0, 0))
    assert perception.angular_velocity == pytest.approx((math.pi, 0, -math.pi / 2))
    assert perception.linear_acceleration == (0, 0, 9.81)


def test_legacy_frame_without_effort(perception_frame):
    assert parse_perception(perception_frame.replace(b"(tau 2)", b"")).effort == []


@pytest.mark.parametrize(
    ("old", "new", "error"),
    [
        (b"q_hj2", b"unknown", "Missing Dancer perception"),
        (b"q_hj2", b"q_hj1", "Duplicate Dancer perception"),
        (b"0.707 0.707", b"0 0", "quaternion norm"),
        (b"(ax -180)", b"(ax nan)", "Invalid ax"),
    ],
)
def test_invalid_frame(perception_frame, old, new, error):
    with pytest.raises(ValueError, match=error):
        parse_perception(perception_frame.replace(old, new, 1))


class FragmentedStream:
    def __init__(self, data):
        self.data = data

    def recv(self, size):
        size = min(size, 3)
        chunk, self.data = self.data[:size], self.data[size:]
        return chunk


def test_reads_fragmented_and_consecutive_tcp_frames(perception_frame):
    frame = len(perception_frame).to_bytes(4, "big") + perception_frame
    connection = FragmentedStream(frame * 2)
    assert receive_frame(connection) == perception_frame
    assert receive_frame(connection) == perception_frame
    with pytest.raises(ConnectionError, match="closed"):
        receive_frame(connection)


def test_rejects_truncated_payload():
    with pytest.raises(ConnectionError, match="closed"):
        receive_frame(FragmentedStream(b"\x00\x00\x00\x04hi"))


def test_head_yaw_uses_named_target_and_gains():
    assert (
        head_yaw_action(["head_pitch_joint", "head_yaw_joint"], [0.0, math.radians(-5)], [1.0, 5.0], [1.0, 0.5])
        == b"(he1 -5 0 5 0.5 0)"
    )


def test_head_yaw_defaults_and_unrelated_commands():
    assert head_yaw_action(["head_yaw_joint"], [math.radians(5)], [], [-1.0]) == b"(he1 5 0 6 0.6 0)"
    assert head_yaw_action(["head_pitch_joint"], [0.0], [], []) == b""


@pytest.mark.parametrize("positions", [[], [math.nan], [1.5]])
def test_rejects_invalid_head_yaw_target(positions):
    with pytest.raises(ValueError, match="head_yaw_joint"):
        head_yaw_action(["head_yaw_joint"], positions, [], [])


def test_leg_control_converts_signs_and_preserves_command_gain_index():
    assert (
        joint_actions(
            ["head_yaw_joint", "r_hip_pitch_joint", "l_calf_joint"],
            [math.radians(5), math.radians(10), math.radians(-20)],
            [5.0, 80.0],
            [0.5, 2.0],
            head_yaw=False,
            legs=True,
        )
        == b"(rle1 -10 0 80 2 0)(lle4 20 0 100 1 0)"
    )


def test_leg_command_reports_target_and_server_limits():
    with pytest.raises(ValueError, match=r"r_hip_roll_joint.*target=0\.2410.*allowed=\[-3\.1400, 0\.1700\]"):
        joint_actions(
            ["l_hip_roll_joint", "r_hip_roll_joint"],
            [0.0, 0.241],
            [35.0, 35.0],
            [1.1, 1.1],
            head_yaw=False,
            legs=True,
        )


@pytest.mark.parametrize("fraction", [0.0, 0.25, 0.5, 0.75, 1.0])
def test_walkready_shoulder_trajectory_uses_continuous_dancer_branch(fraction):
    left = -1.5708 + SHOULDER_PITCH_TURNS["l_shoulder_pitch_joint"]
    target = left + (math.pi / 2 - left) * fraction
    actions = joint_actions(
        ["l_shoulder_pitch_joint", "r_shoulder_pitch_joint"],
        [target, -target],
        [],
        [],
        head_yaw=False,
        legs=False,
        upper_body=True,
    )
    left_target = float(actions.split()[1])
    right_target = float(actions.split(b")(")[1].split()[1])
    assert left_target == right_target == pytest.approx(-180.0 * fraction, abs=0.001)


def test_rgbd_v1_payload_matches_perception_announcement(perception_frame):
    name = b"rgbd"
    rgb, depth = b"\x00\x80\xff", b"\xe8\x03"
    header = RGBD_HEADER.pack(
        b"RGBD",
        1,
        3,
        RGBD_HEADER.size + len(name),
        0.125,
        4,
        1,
        1,
        345.0,
        345.0,
        0.0,
        0.0,
        0.001,
        len(rgb),
        len(depth),
        len(name),
    )
    announcement = parse_perception(perception_frame + b" (RGBD (n rgbd) (f 4))").rgbd
    frame = parse_rgbd(header + name + rgb + depth)
    assert announcement == ((frame.name, frame.frame),)
    assert (frame.sec, frame.nanosec) == (0, 125_000_000)
    assert frame.rgb == rgb and frame.depth == depth
    assert frame.depth_scale == pytest.approx(0.001)
    with pytest.raises(ValueError, match="payload size mismatch"):
        parse_rgbd(header + name + rgb)
