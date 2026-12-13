"""Validate generated feedback message arrays; DDS and motion need separate acceptance."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest
from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, joint_feedback
from bitbots_mujoco_sim.rcssservermj_protocol import parse_motion_perception

HAS_ROS = importlib.util.find_spec("rclpy") is not None


@pytest.mark.skipif(not HAS_ROS, reason="Requires built project ROS messages in Linux Pixi")
@pytest.mark.parametrize(
    "parameters,reason",
    [
        (["-p", "startup_hold_timeout:=10.0"], "explicit initial_beam"),
    ],
)
def test_canonical_node_rejects_hold_without_placement(parameters, reason):
    import rclpy
    from bitbots_mujoco_sim.rcssservermj_node import RcssServerMotion

    rclpy.init(args=["--ros-args", *parameters])
    try:
        with pytest.raises(ValueError, match=reason):
            RcssServerMotion()
    finally:
        rclpy.try_shutdown()


@pytest.mark.skipif(not HAS_ROS, reason="Requires built project ROS messages in Linux Pixi")
def test_initial_placement_waits_for_fresh_feedback_and_sends_one_reply(monkeypatch):
    from threading import Event

    import rclpy
    from bitbots_mujoco_sim import rcssservermj_node

    stopping = Event()

    def sample(timestamp, angle):
        return (
            f"(time (now {timestamp}))(GS (gp first_half)(s initial)(TI (n BitBots))(TI (n Rival)))"
            "(pos (n torso_pos)(p -2 1 0.385))(quat (n torso_quat)(q 0.7071067811865476 0 0 -0.7071067811865476))(GYR (n torso_gyro)(rt 0 0 0))"
            "(ACC (n torso_acc)(a 0 0 9.81))"
            + "".join(f"(HJ (n {joint.sensor})(ax {angle})(vx 0))" for joint in JOINTS)
        ).encode("ascii")

    packets = iter([sample(0.02, 45), sample(0.04, 0), sample(0.06, 0)])

    def receive(connection, limit):
        packet = next(packets, None)
        if packet is None:
            stopping.set()
            return b"(syn)"
        return packet

    connection = MagicMock()
    connection.__enter__.return_value = connection
    sent = []
    monkeypatch.setattr(rcssservermj_node, "receive_payload", receive)
    monkeypatch.setattr(rcssservermj_node, "send_packet", lambda connection, message: sent.append(message))
    monkeypatch.setattr(rcssservermj_node.socket, "create_connection", Mock(return_value=connection))
    rclpy.init(args=["--ros-args", "-p", "initial_beam:=[-2.0,1.0,-90.0]", "-p", "startup_hold_timeout:=10.0"])
    node = None
    try:
        node = rcssservermj_node.RcssServerMotion()
        node._publish = Mock()
        node.run(stopping)
        assert sent[0] == "(init PiPlus BitBots 1)"
        assert sent[1].startswith("(beam -2 1 -90)")
        assert sent[1].count("(syn)") == 1
        assert len(sent) == 4  # registration and exactly one reply per sample
        assert sum("(beam " in message for message in sent) == 1
        assert [call.args[0].time_ns for call in node._publish.call_args_list] == [40_000_000, 60_000_000]
        assert all(value == 0.0 for value in node._publish.call_args.args[1])
        assert all(target.position_deg == 0.0 for target in node._commands._targets.values())
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.skipif(not HAS_ROS, reason="Requires the installed PiPlus MJCF and ROS motion module")
def test_client_gains_equal_the_compiled_native_actuators():
    import mujoco
    from ament_index_python.packages import get_package_share_directory
    from bitbots_mujoco_sim.rcssservermj_node import _native_gains

    path = Path(get_package_share_directory("bitbots_mujoco_sim")) / "xml" / "pi_plus.xml"
    compiled = mujoco.MjModel.from_xml_path(str(path))
    gains = _native_gains()
    assert len(gains) == len(JOINTS)
    for joint in JOINTS:
        actuator = compiled.actuator(joint.name.removesuffix("_joint"))
        assert gains[joint.name] == pytest.approx((actuator.gainprm[0], -actuator.biasprm[2]))


@pytest.mark.skipif(not HAS_ROS, reason="Requires the Linux ROS motion module")
def test_shutdown_unblocks_a_partially_received_tcp_packet():
    import socket
    from threading import Lock, Thread

    from bitbots_mujoco_sim.rcssservermj_node import RcssServerMotion
    from bitbots_mujoco_sim.rcssservermj_protocol import receive_packet

    first, second = socket.socketpair()
    outcome = []

    def receive():
        try:
            receive_packet(first)
        except (ConnectionError, OSError):
            outcome.append("unblocked")

    try:
        second.sendall(b"\x00\x00")  # Incomplete length prefix, then a silent peer.
        worker = Thread(target=receive, daemon=True)
        worker.start()
        peer = SimpleNamespace(_connection_lock=Lock(), _connection=first)
        RcssServerMotion.interrupt_connection(peer)
        worker.join(timeout=1)
        assert not worker.is_alive()
        assert outcome == ["unblocked"]
    finally:
        first.close()
        second.close()


@pytest.mark.skipif(not HAS_ROS, reason="Requires built project ROS messages in Linux Pixi")
def test_feedback_publishes_native_joint_arrays():
    from bitbots_mujoco_sim.rcssservermj_node import RcssServerMotion

    packet = "(time (now 1.5))(quat (n torso_quat)(q 1 0 0 0))"
    packet += "(GYR (n torso_gyro)(rt 0 0 0))(ACC (n torso_acc)(a 0 0 9.81))"
    packet += "".join(f"(HJ (n {joint.sensor})(ax 0)(vx 0)(tau 1))" for joint in JOINTS)
    sample = parse_motion_perception(packet)
    peer = SimpleNamespace(_clock_publisher=Mock(), _joints=Mock(), _imu=Mock(), imu_frame="base_link")
    RcssServerMotion._publish(peer, sample, *joint_feedback(sample))
    normal = peer._joints.publish.call_args.args[0]
    assert len(normal.name) == len(normal.position) == len(normal.velocity) == len(JOINTS)
    assert normal.name == [joint.name for joint in JOINTS]
    assert list(normal.effort) == [1.0] * len(JOINTS)
    assert peer._imu.publish.call_args.args[0].header.frame_id == "base_link"


@pytest.mark.skipif(not HAS_ROS, reason="Requires built project ROS messages in Linux Pixi")
def test_rgbd_publishes_synchronised_left_eye_messages():
    import struct

    import numpy as np
    from bitbots_mujoco_sim.rcssservermj_node import RcssServerMotion
    from bitbots_mujoco_sim.rcssservermj_protocol import RgbdFrame

    peer = SimpleNamespace(_rgb_image=Mock(), _depth_image=Mock(), _camera_info=Mock())
    frame = RgbdFrame(
        "rgbd",
        42,
        1_250_000_000,
        2,
        1,
        (2.0, 3.0, 1.0, 0.5),
        0.001,
        b"\x00\x01\x02\x03\x04\x05",
        struct.pack("<2H", 1500, 0),
    )
    RcssServerMotion._publish_rgbd(peer, frame)
    rgb = peer._rgb_image.publish.call_args.args[0]
    depth = peer._depth_image.publish.call_args.args[0]
    info = peer._camera_info.publish.call_args.args[0]
    assert rgb.header == depth.header == info.header
    assert rgb.header.frame_id == "dancer_camera_optical_frame"
    assert (rgb.header.stamp.sec, rgb.header.stamp.nanosec) == (1, 250_000_000)
    assert rgb.encoding == "rgb8" and bytes(rgb.data) == frame.rgb
    assert depth.encoding == "32FC1" and not depth.is_bigendian
    np.testing.assert_allclose(np.frombuffer(depth.data, dtype="<f4"), [1.5, np.nan])
    assert list(info.k) == [2.0, 0.0, 1.0, 0.0, 3.0, 0.5, 0.0, 0.0, 1.0]


@pytest.mark.skipif(not HAS_ROS, reason="Requires built project ROS messages in Linux Pixi")
@pytest.mark.parametrize("rgbd", [False, True])
def test_invalid_text_recovers_only_when_no_image_announcements_can_be_lost(monkeypatch, rgbd):
    from threading import Event

    import rclpy
    from bitbots_mujoco_sim import rcssservermj_node

    stopping = Event()
    sample = "(time (now 1.5))(quat (n torso_quat)(q 1 0 0 0))"
    sample += "(GYR (n torso_gyro)(rt 0 0 0))(ACC (n torso_acc)(a 0 0 9.81))"
    sample += "".join(f"(HJ (n {joint.sensor})(ax 0)(vx 0))" for joint in (JOINTS))
    packets = iter([b"\xff", sample.encode("ascii")])

    def receive(connection, limit):
        packet = next(packets, None)
        if packet is None:
            stopping.set()
            return b"(syn)"
        return packet

    connection = MagicMock()
    connection.__enter__.return_value = connection
    monkeypatch.setattr(rcssservermj_node, "receive_payload", receive)
    monkeypatch.setattr(rcssservermj_node.socket, "create_connection", Mock(return_value=connection))
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            f"enable_rgbd:={str(rgbd).lower()}",
        ]
    )
    node = None
    try:
        node = rcssservermj_node.RcssServerMotion()
        node._send_reply = Mock()
        node._publish = Mock()
        if rgbd:
            with pytest.raises(rcssservermj_node.ProtocolError, match="incomplete RGB-D sensor cycle"):
                node.run(stopping)
            node._send_reply.assert_not_called()
            node._publish.assert_not_called()
            return
        node.run(stopping)
        assert [call.kwargs["valid_feedback"] for call in node._send_reply.call_args_list] == [False, True]
        assert [call.args[0] for call in connection.settimeout.call_args_list] == [
            node.startup_socket_timeout,
            node.socket_timeout,
        ]
        assert node._publish.call_args.args[0].time_ns == 1_500_000_000
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.skipif(not HAS_ROS, reason="Requires built project ROS messages in Linux Pixi")
def test_real_node_initialization_preserves_ros_clock_and_parameter_events():
    import rclpy
    from bitbots_mujoco_sim.rcssservermj_node import RcssServerMotion

    rclpy.init(args=["--ros-args", "-p", "enable_symbolic_vision:=true"])
    node = None
    try:
        node = RcssServerMotion()
        assert node.get_clock().now().nanoseconds >= 0
        assert node.declare_parameter("audit_parameter_after_init", True).value
        assert node._clock_publisher is not None
        assert node._raw_perceptions is not None
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
