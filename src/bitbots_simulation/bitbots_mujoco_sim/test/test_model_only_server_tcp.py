"""Opt-in wire integration against an independently started model-only server.

Run against an isolated server: this test registers a robot and commands its
simulated joints. It does not start ROS controllers or validate balance.
"""

import math
import os
import socket

import pytest
from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, MotorCommands, joint_feedback
from bitbots_mujoco_sim.rcssservermj_protocol import (
    init_message,
    initial_beam_message,
    parse_motion_perception,
    parse_sexpressions,
    receive_packet,
    send_packet,
)


@pytest.mark.parametrize("team", ["ModelContract", "ModelContractRival"])
def test_model_only_server_registration_placement_and_motor_feedback(team):
    endpoint = os.environ.get("MACAO_TEST_AGENT_ENDPOINT")
    if endpoint is None:
        pytest.skip("Set MACAO_TEST_AGENT_ENDPOINT to an isolated model-only server host:port")
    host, port = endpoint.rsplit(":", 1)
    commands = MotorCommands({joint.name: (3.0, 0.2) for joint in JOINTS}, timeout=2.0)
    head = next(index for index, joint in enumerate(JOINTS) if joint.name == "head_yaw_joint")
    with socket.create_connection((host, int(port)), timeout=30) as connection:
        send_packet(connection, init_message(team, 1))
        packet = receive_packet(connection)
        before = parse_motion_perception(packet)
        assert len(joint_feedback(before)[0]) == len(JOINTS)
        (game,) = [node for node in parse_sexpressions(packet) if node[0] == "GS"]
        left = any(child == ["tl", team] for child in game[1:])
        send_packet(connection, initial_beam_message(packet, [-2.0, 1.0, -90.0], team=team) + "(syn)")
        packet = receive_packet(connection)
        after = parse_motion_perception(packet)
        positions, _, _ = joint_feedback(after)
        assert after.time_ns >= before.time_ns
        # Truth is used only by this test to inspect placement, never published to ROS.
        (position,) = [node for node in parse_sexpressions(packet) if node[0] == "pos" and ["n", "torso_pos"] in node]
        (xyz,) = [child[1:] for child in position[1:] if child[0] == "p"]
        assert list(map(float, xyz[:2])) == pytest.approx([-2.0, 1.0] if left else [2.0, -1.0], abs=0.03)
        assert max(abs(value) for value in positions) < 0.2  # reset, not pre-beam shoulder refs
        desired = positions.copy()
        desired[head] = 0.15
        head_angles = []
        previous = after.time_ns
        for index in range(20):
            now = index * 0.02
            commands.update([joint.name for joint in JOINTS], desired, [], [], now)
            send_packet(connection, commands.reply(now))
            sample = parse_motion_perception(receive_packet(connection))
            angles, velocities, efforts = joint_feedback(sample)
            assert sample.time_ns > previous
            previous = sample.time_ns
            assert len(angles) == len(velocities) == len(efforts) == len(JOINTS)
            assert all(math.isfinite(value) for value in angles + velocities + efforts)
            head_angles.append(angles[head])
        assert max(head_angles) > positions[head] + 0.02
