"""Validate generated feedback message arrays; DDS and motion need separate acceptance."""

import importlib.util
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from bitbots_mujoco_sim.rcssservermj_piplus import JOINTS, joint_feedback
from bitbots_mujoco_sim.rcssservermj_protocol import parse_motion_perception

HAS_ROS = importlib.util.find_spec("rclpy") is not None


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
