import math
import socket
import struct
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock

import pytest
from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, LEGACY_JOINTS, MotorCommands, joint_feedback, model_joints
from bitbots_mujoco_sim.rcssservermj_protocol import (
    MAX_RGBD_FRAME_BYTES,
    ProtocolError,
    ServerRejectedError,
    init_message,
    parse_motion_perception,
    parse_rgbd,
    receive_packet,
    receive_payload,
    rgbd_announcements,
    send_packet,
)

TORSO = "(time (now 1.24))(GYR (n torso_gyro) (rt 0 90 -90))(ACC (n torso_acc) (a 0 0 9.81))"
TORSO += "(quat (n torso_quat) (q 0.707 0 0 0.707))"
POSITIONS = "".join(f"(HJ (n {joint.sensor})(ax 45)(vx 90))" for joint in JOINTS)
WAIST = "(HJ (n q_tj1)(ax 0)(vx 0))"


def test_piplus_joint_names_cover_native_hinges():
    native_model = ET.parse(Path(__file__).parents[1] / "xml" / "pi_plus.xml")
    names = {actuator.attrib["joint"] for actuator in native_model.findall("./actuator/position")}
    assert names == {joint.name for joint in JOINTS}
    assert len(names) == len(JOINTS)
    assert len({joint.sensor for joint in JOINTS}) == len(JOINTS)
    assert len({joint.actuator for joint in JOINTS}) == len(JOINTS)


def test_feedback_uses_ros_units_without_remapping_native_axes():
    frame = parse_motion_perception(TORSO + "(See (B (pol 1.5 0 0)))" + POSITIONS)
    assert frame.time_ns == 1_240_000_000
    assert frame.acceleration == (0.0, 0.0, 9.81)
    assert frame.gyro == (0.0, 90.0, -90.0)
    assert frame.orientation_wxyz == (0.707, 0.0, 0.0, 0.707)
    positions, velocities, efforts = joint_feedback(frame)
    head = next(i for i, joint in enumerate(JOINTS) if joint.name == "head_yaw_joint")
    hip = next(i for i, joint in enumerate(JOINTS) if joint.name == "r_hip_pitch_joint")
    assert positions[head] == pytest.approx(math.pi / 4)
    assert velocities[head] == pytest.approx(math.pi / 2)
    assert positions[hip] == pytest.approx(math.pi / 4)
    assert velocities[hip] == pytest.approx(math.pi / 2)
    assert not efforts


def test_macao_efforts_use_native_joint_order_():
    feedback = "".join(f"(HJ (n {joint.sensor})(ax 0)(vx 0)(tau 1.25))" for joint in reversed(JOINTS))
    frame = parse_motion_perception(TORSO + feedback)
    _, _, efforts = joint_feedback(frame)
    assert efforts == [1.25] * len(JOINTS)

    partial = feedback.replace("(tau 1.25)", "", 1)
    _, _, efforts = joint_feedback(parse_motion_perception(TORSO + partial))
    assert not efforts

    with pytest.raises(ProtocolError, match="non-finite.*tau"):
        parse_motion_perception(TORSO + feedback.replace("(tau 1.25)", "(tau nan)", 1))


def test_malformed_or_incomplete_feedback_is_rejected():
    with pytest.raises(ProtocolError, match="torso_gyro"):
        parse_motion_perception("(time (now 1.24))" + POSITIONS)
    with pytest.raises(ProtocolError, match="non-finite"):
        parse_motion_perception(TORSO.replace("9.81", "nan") + POSITIONS)
    with pytest.raises(ProtocolError, match="duplicate joint"):
        parse_motion_perception(TORSO + POSITIONS + WAIST + WAIST)
    with pytest.raises(ProtocolError, match="Unexpected.*q_tj1"):
        joint_feedback(parse_motion_perception(TORSO + POSITIONS + WAIST))
    with pytest.raises(ProtocolError, match="missing"):
        joint_feedback(parse_motion_perception(TORSO + POSITIONS.replace("(HJ (n q_head_yaw)(ax 45)(vx 90))", "")))
    with pytest.raises(ProtocolError, match="unit quaternion"):
        parse_motion_perception(TORSO.replace("0.707", "0") + POSITIONS)
    with pytest.raises(ProtocolError, match="unclosed"):
        parse_motion_perception(TORSO + POSITIONS + "(")
    with pytest.raises(ServerRejectedError):
        parse_motion_perception("(error)")


def test_tcp_packets_handle_fragmented_reads_and_eof():
    connection = Mock(spec=socket.socket)
    header = struct.pack("!I", 5)
    send_packet(connection, "(syn)")
    connection.sendall.assert_called_once_with(header + b"(syn)")
    connection.recv.side_effect = [header[:2], header[2:], b"(s", b"yn)", header, b"(abc)", b""]
    assert receive_packet(connection) == "(syn)"
    assert receive_packet(connection) == "(abc)"
    with pytest.raises(ConnectionError):
        receive_packet(connection)


def test_rgbd_frame_with_native_camera_resolution_and_capture_time():
    width, height = 672, 376
    name = b"rgbd"
    rgb = bytes(3 * width * height)
    depth = bytes(2 * width * height)
    header = struct.Struct("<4sBBHdIHH5fIII")
    payload = (
        header.pack(
            b"RGBD",
            1,
            3,
            header.size + len(name),
            1.25,
            42,
            width,
            height,
            362.0,
            362.0,
            336.0,
            188.0,
            0.001,
            len(rgb),
            len(depth),
            len(name),
        )
        + name
        + rgb
        + depth
    )
    text = TORSO + "(RGBD (n rgbd) (f 42))"
    connection = Mock(spec=socket.socket)
    connection.recv.side_effect = [
        struct.pack("!I", len(text)),
        text.encode("ascii"),
        struct.pack("!I", len(payload)),
        payload[:100],
        payload[100:],
        struct.pack("!I", 5),
        b"(syn)",
    ]
    announcements = rgbd_announcements(receive_packet(connection))
    image = parse_rgbd(receive_payload(connection, MAX_RGBD_FRAME_BYTES))
    assert announcements == {(image.name, image.frame_id)} == {("rgbd", 42)}
    assert (image.width, image.height) == (width, height)
    assert image.time_ns == 1_250_000_000
    assert image.intrinsics == (362.0, 362.0, 336.0, 188.0)
    assert image.depth_scale == pytest.approx(0.001)
    assert image.rgb == rgb and image.depth == depth
    assert receive_packet(connection) == "(syn)"
    with pytest.raises(ProtocolError, match="payload length"):
        parse_rgbd(payload[:-1])


def test_quoted_atoms_in_other_perceptions_do_not_break_motion_or_rgbd():
    packet = TORSO + POSITIONS + '(note (text "camera (calibrating"))(RGBD (n rgbd) (f 42))'
    assert parse_motion_perception(packet).time_ns == 1_240_000_000
    assert rgbd_announcements(packet) == {("rgbd", 42)}


@pytest.mark.parametrize("frame_id", ["-1", "4294967296", "nan"])
def test_malformed_rgbd_announcement_does_not_change_the_motion_parser(frame_id):
    packet = TORSO + POSITIONS + f"(RGBD (n rgbd) (f {frame_id}))"
    assert parse_motion_perception(packet).time_ns == 1_240_000_000
    with pytest.raises(ProtocolError, match="RGB-D frame ID"):
        rgbd_announcements(packet)


def test_init_rejects_non_atoms_and_out_of_range_player():
    assert init_message("Bit-Bots", 1) == "(init BitBotsPiPlus Bit-Bots 1)"
    with pytest.raises(ValueError, match="team"):
        init_message("Bit Bots", 1)
    with pytest.raises(ValueError, match="player_number"):
        init_message("BitBots", 0)
    assert init_message("Bit-Bots", 1, "PiPlus") == "(init PiPlus Bit-Bots 1)"
    with pytest.raises(ValueError, match="server_model"):
        init_message("BitBots", 1, "Unknown")


def test_model_selection_is_explicit_and_never_falls_back_to_legacy_names():
    assert model_joints("BitBotsPiPlus") == JOINTS
    assert model_joints("PiPlus", enable_rgbd=True) == LEGACY_JOINTS
    with pytest.raises(ValueError, match="no RGB-D"):
        model_joints("BitBotsPiPlus", enable_rgbd=True)
    with pytest.raises(ValueError, match="Unsupported"):
        model_joints("Unknown")
    legacy_feedback = TORSO + "".join(
        f"(HJ (n {joint.sensor})(ax {index})(vx 0))" for index, joint in enumerate(LEGACY_JOINTS)
    )
    frame = parse_motion_perception(legacy_feedback)
    with pytest.raises(ProtocolError, match="missing"):
        joint_feedback(frame)
    positions, _, _ = joint_feedback(frame, LEGACY_JOINTS)
    assert positions == pytest.approx([math.radians(index) for index in range(len(LEGACY_JOINTS))])
    commands = MotorCommands({joint.name: (3.0, 0.2) for joint in LEGACY_JOINTS}, 0.25, LEGACY_JOINTS)
    commands.update(["head_yaw_joint"], [math.radians(5)], [], [], 0.0)
    assert commands.reply(0.0) == "(he1 5 0 3 0.2 0)(syn)"


@pytest.fixture
def commands():
    gains = {joint.name: (3.0, 0.2) for joint in JOINTS}
    return MotorCommands(gains, timeout=0.25)


def test_partial_commands_keep_other_joints_and_release_each_expired_target(commands):
    commands.update(["r_hip_pitch_joint"], [math.radians(10)], [], [], received=0.0)
    assert commands.reply(0.0) == "(r_hip_pitch 10 0 3 0.2 0)(syn)"
    commands.update(["head_yaw_joint"], [math.radians(5)], [4.0], [0.0], received=0.1)
    assert "(head_yaw 5 0 4 0.2 0)" in commands.reply(0.1)
    assert commands.reply(0.25) == "(head_yaw 5 0 4 0.2 0)(r_hip_pitch 0 0 0 0 0)(syn)"
    assert commands.reply(0.4) == "(head_yaw 0 0 0 0 0)(syn)"
    assert commands.reply(0.5) == "(syn)"


def test_bad_commands_are_atomic_and_invalid_feedback_releases_motor_targets(commands):
    commands.update(["head_yaw_joint"], [math.radians(5)], [], [], received=0.0)
    with pytest.raises(ValueError, match="non-finite"):
        commands.update(["head_yaw_joint", "r_calf_joint"], [0.0, math.nan], [], [], received=0.01)
    with pytest.raises(ValueError, match="arrays"):
        commands.update(["head_yaw_joint"], [], [], [], received=0.01)
    with pytest.raises(ValueError, match="unsupported"):
        commands.update(["waist_yaw_joint"], [0.0], [], [], received=0.01)
    assert commands.reply(0.02) == "(head_yaw 5 0 3 0.2 0)(syn)"
    assert commands.reply(0.03, valid_feedback=False) == "(head_yaw 0 0 0 0 0)(syn)"
    assert commands.reply(0.04) == "(syn)"


def test_initial_pose_hold_ends_at_first_valid_command(commands):
    positions = [math.radians(5)] * len(JOINTS)
    assert commands.hold_initial_pose(positions, now=0.0, duration=2.0)
    assert not commands.hold_initial_pose(positions, now=1.0, duration=2.0)
    assert "(head_yaw 5 0 3 0.2 0)" in commands.reply(1.0)

    with pytest.raises(ValueError, match="non-finite"):
        commands.update(["head_yaw_joint"], [math.nan], [], [], received=1.1)
    assert "(head_yaw 5 0 3 0.2 0)" in commands.reply(1.2)

    commands.update(["head_yaw_joint"], [0.0], [], [], received=1.3)
    reply = commands.reply(1.3)
    assert "(head_yaw 0 0 3 0.2 0)" in reply
    assert "(r_hip_pitch 0 0 0 0 0)" in reply
    assert not commands.startup_hold_expired(2.0)
    assert not commands.hold_initial_pose(positions, now=2.0, duration=2.0)


def test_initial_pose_hold_releases_on_missing_feedback_or_timeout(commands):
    assert commands.hold_initial_pose([0.0] * len(JOINTS), now=0.0, duration=2.0)
    commands.reply(0.0)
    assert "(head_yaw 0 0 0 0 0)" in commands.reply(1.0, valid_feedback=False)
    assert commands.reply(1.1) == "(syn)"
    assert not commands.startup_hold_expired(1.9)
    assert commands.startup_hold_expired(2.0)


def test_configured_beam_requires_initial_and_preserves_wire_units():
    from bitbots_mujoco_sim.rcssservermj_protocol import ProtocolError, initial_beam_message

    assert initial_beam_message("(GS (pm Initial))", [-2.0, 1.0, -90.0]) == "(beam -2 1 -90)"
    native_packet = "(GS (pm Initial)(tl Ours)(tr Rival))"
    for team in ("Ours", "Rival"):
        assert initial_beam_message(native_packet, [-2.0, 1.0, -90.0], team=team) == "(beam -2 1 -90)"
    with pytest.raises(ProtocolError, match="team record"):
        initial_beam_message(native_packet, [-2.0, 1.0, -90.0], team="Missing")
    packet_with_sides = "(GS (s initial)(TI (n Ours)(side left))(TI (n Rival)(side right)))"
    assert (
        initial_beam_message(packet_with_sides, [-2.0, 1.0, -90.0], team="Ours", server_model="PiPlus")
        == "(beam -2 1 -90)"
    )
    assert (
        initial_beam_message(packet_with_sides, [-2.0, 1.0, -90.0], team="Rival", server_model="PiPlus")
        == "(beam -2 -1 -90)"
    )
    for packet in ("(GS (s playing))", "(GS (s ready))", "(time (now 1))"):
        with pytest.raises(ProtocolError):
            initial_beam_message(packet, [-2.0, 1.0, -90.0])
