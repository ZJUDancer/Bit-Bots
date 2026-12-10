"""Opt-in real camera/motor check against an isolated canonical Macao server.

Start the server with RGB-D enabled. This test registers simulated PiPlus robots
and commands joints; do not point it at an existing shared match.
"""

import math
import os
import socket

import pytest
from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, MotorCommands, joint_feedback
from bitbots_mujoco_sim.rcssservermj_protocol import (
    MAX_RGBD_FRAME_BYTES,
    RGBD_MAGIC,
    decode_perception,
    init_message,
    initial_beam_message,
    parse_motion_perception,
    parse_rgbd,
    parse_sexpressions,
    receive_payload,
    rgbd_announcements,
    send_packet,
)


def perception(connection):
    payload = receive_payload(connection, MAX_RGBD_FRAME_BYTES)
    assert not payload.startswith(RGBD_MAGIC), "Expected the regular perception before images"
    text = decode_perception(payload)
    frames = []
    pending = rgbd_announcements(text)
    for _ in pending:
        frame = parse_rgbd(receive_payload(connection, MAX_RGBD_FRAME_BYTES))
        assert (frame.name, frame.frame_id) in pending
        frames.append(frame)
    return text, frames


@pytest.mark.parametrize("team", ["CanonicalProbe", "CanonicalProbeRival"])
def test_native_motors_rgbd_and_hsl_state_on_existing_server(team):
    endpoint = os.environ.get("MACAO_TEST_AGENT_ENDPOINT")
    if endpoint is None:
        pytest.skip("Set MACAO_TEST_AGENT_ENDPOINT to an isolated --rgbd canonical server")
    host, port = endpoint.rsplit(":", 1)
    commands = MotorCommands({joint.name: (3.0, 0.2) for joint in JOINTS}, timeout=2.0)
    with socket.create_connection((host, int(port)), timeout=60) as connection:
        send_packet(connection, init_message(team, 1))
        text, _ = perception(connection)
        (game,) = [node for node in parse_sexpressions(text) if node[0] == "GS"]
        teams = [node for node in game[1:] if node[0] == "TI"]
        home = any(child == ["n", team] for child in teams[0][1:])
        send_packet(connection, initial_beam_message(text, [-2.0, 1.0, -90.0], team=team) + "(rgbd 1 rgb 1)(syn)")
        text, _ = perception(connection)
        sample = parse_motion_perception(text)
        positions, _, _ = joint_feedback(sample)
        # Position truth is confined to this test, never used by localization.
        (position,) = [node for node in parse_sexpressions(text) if node[0] == "pos" and ["n", "torso_pos"] in node]
        (xyz,) = [child[1:] for child in position[1:] if child[0] == "p"]
        assert list(map(float, xyz[:2])) == pytest.approx([-2.0, 1.0] if home else [2.0, -1.0], abs=0.03)
        head = next(i for i, joint in enumerate(JOINTS) if joint.name == "head_yaw_joint")
        target = positions.copy()
        target[head] = 0.15
        images, angles, times = [], [], []
        for cycle in range(30):
            commands.update([joint.name for joint in JOINTS], target, [], [], cycle * 0.02)
            send_packet(connection, commands.reply(cycle * 0.02))
            text, frames = perception(connection)
            sample = parse_motion_perception(text)
            feedback, velocity, efforts = joint_feedback(sample)
            assert all(math.isfinite(v) for v in feedback + velocity + efforts)
            assert "(gp first_half)" in text and "(s initial)" in text and "(mb " in text
            images.extend(frames)
            angles.append(feedback[head])
            times.append(sample.time_ns)
        assert max(angles) > positions[head] + 0.02
        assert all(b >= a for a, b in zip(times, times[1:], strict=False)) and times[-1] > times[0]
        assert images, "No actual RGB-D frame arrived"
        for frame in images:
            assert frame.name == "rgbd"
            assert len(frame.rgb) == frame.width * frame.height * 3
            assert len(frame.depth) == frame.width * frame.height * 2
            assert all(math.isfinite(v) for v in frame.intrinsics)
            assert frame.time_ns <= times[-1]
        print(f"{team}: {len(images)} real RGB-D frames, native head control and HSL state passed")
