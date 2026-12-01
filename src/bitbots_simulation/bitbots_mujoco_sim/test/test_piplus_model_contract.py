"""Check the actual model boundary, not just agreement of encoder and decoder."""

import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from bitbots_mujoco_sim.rcssservermj_piplus import (
    JOINTS,
    SHOULDER_PITCH_TURNS,
    MotorCommands,
    joint_feedback,
    server_position,
)
from bitbots_mujoco_sim.rcssservermj_protocol import MotionPerception

PACKAGE = Path(__file__).parents[1]
REPOSITORY = PACKAGE.parents[2]


def test_references_are_taken_from_the_native_model_contract():
    tree = ET.parse(PACKAGE / "xml" / "pi_plus.xml")
    native = {joint.get("name"): float(joint.get("ref", "0")) for joint in tree.findall(".//joint[@name]")}
    for joint in JOINTS:
        assert joint.reference == native[joint.name]


def test_reference_pose_feedback_and_command_roundtrip():
    sample = MotionPerception(0, {joint.sensor: (0.0, 0.0) for joint in JOINTS} | {"q_tj1": (0.0, 0.0)},
                              (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 9.81))
    positions, _, _ = joint_feedback(sample)
    assert positions == [joint.reference for joint in JOINTS]
    for joint, position in zip(JOINTS, positions, strict=True):
        assert server_position(joint, position) == pytest.approx(0.0)


def test_walkready_animation_uses_the_short_legal_shoulder_path():
    # Start from the measured neutral pose, on the same turn as the real animation.
    path = REPOSITORY / "src/bitbots_robot/piplus_animations/animations/misc/walkready.json"
    goals = json.loads(path.read_text())["keyframes"][0]["goals"]
    for joint in JOINTS:
        if joint.name not in SHOULDER_PITCH_TURNS:
            continue
        start = joint.reference + SHOULDER_PITCH_TURNS[joint.name]
        finish = math.radians(goals[joint.name])
        positions = [server_position(joint, position) for position in np.linspace(start, finish, 101)]
        assert positions[0] == pytest.approx(0.0)
        assert all(-4.18 <= position <= 1.04 for position in positions)
        assert max(abs(b - a) for a, b in zip(positions, positions[1:])) < 0.05
        assert positions[-1] == pytest.approx(-math.pi, abs=1e-5)


def test_impossible_shoulder_target_rejected_without_overwriting_previous_command():
    joint = next(joint for joint in JOINTS if joint.name == "l_shoulder_pitch_joint")
    commands = MotorCommands({item.name: (3.0, 0.2) for item in JOINTS}, 0.25, (10.0, 0.5))
    commands.update([joint.name], [joint.reference], [], [], 0.0)
    with pytest.raises(ValueError, match="no equivalent"):
        commands.update([joint.name], [joint.reference + 1.5], [], [], 0.1)
    assert "(lae1 0 0 3 0.2 0)" in commands.reply(0.1)


@pytest.fixture
def models():
    mujoco = pytest.importorskip("mujoco")
    server_path = os.environ.get("MACAO_SERVER_MODEL")
    if server_path is None:
        pytest.skip("Set MACAO_SERVER_MODEL to the actual match server PiPlus robot.xml")
    server = mujoco.MjModel.from_xml_path(server_path)
    native = mujoco.MjModel.from_xml_path(str(PACKAGE / "xml" / "pi_plus.xml"))
    return mujoco, server, native


def selected_urdf_joints(symbolic):
    # Inspect only the two explicit xacro branches. This is a structural/FK test,
    # not a replacement for expanding the file with xacro in the Linux workspace.
    root = ET.parse(REPOSITORY / "src/bitbots_robot/piplus_description/urdf/pi_plus_22dof.urdf.xacro").getroot()
    namespace = "{http://www.ros.org/wiki/xacro}"

    def visit(node):
        if node.tag in {namespace + "if", namespace + "unless"}:
            assert node.get("value") == "$(arg dancer_camera)"
            if symbolic != (node.tag == namespace + "if"):
                return
        if node.tag == "joint":
            yield node
        for child in node:
            yield from visit(child)

    return list(visit(root))


def urdf_transforms(mujoco, joints, angles):
    transforms = {"base_link": np.eye(4)}
    remaining = list(joints)
    while remaining:
        progressed = False
        for joint in remaining[:]:
            parent = joint.find("parent").get("link")
            if parent not in transforms:
                continue
            origin = joint.find("origin")
            transform = np.eye(4)
            transform[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            quaternion, rotation = np.empty(4), np.empty(9)
            # URDF RPY is fixed-axis rotation. Use MuJoCo helpers, not custom quaternion math.
            mujoco.mju_euler2Quat(quaternion, np.fromstring(origin.get("rpy", "0 0 0"), sep=" "), "XYZ")
            mujoco.mju_quat2Mat(rotation, quaternion)
            transform[:3, :3] = rotation.reshape(3, 3)
            if joint.get("type") != "fixed":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                mujoco.mju_axisAngle2Quat(quaternion, axis, angles[joint.get("name")])
                mujoco.mju_quat2Mat(rotation, quaternion)
                transform[:3, :3] = transform[:3, :3] @ rotation.reshape(3, 3)
            child = joint.find("child").get("link")
            assert child not in transforms, f"Duplicate TF child {child}"
            transforms[child] = transforms[parent] @ transform
            remaining.remove(joint)
            progressed = True
        assert progressed, "URDF is disconnected or cyclic"
    return transforms


def test_server_axes_and_references_match_transport_mapping(models):
    mujoco, server, native = models
    server_data, native_data = mujoco.MjData(server), mujoco.MjData(native)
    mujoco.mj_forward(server, server_data)
    mujoco.mj_forward(native, native_data)
    for joint in JOINTS:
        server_joint, native_joint = server.joint(joint.name), native.joint(joint.name)
        np.testing.assert_allclose(server_data.xaxis[server_joint.id] * joint.direction,
                                   native_data.xaxis[native_joint.id], atol=1e-8)
        assert joint.reference == native.qpos0[native_joint.qposadr[0]]
    imu_site = server.site("torso")
    np.testing.assert_allclose(server.site_pos[imu_site.id], 0, atol=1e-12)
    assert server.body(server.site_bodyid[imu_site.id]).name == "torso"


@pytest.mark.parametrize("waist", [-0.3, 0.0, 0.3])
def test_camera_tf_matches_actual_server_with_head_and_waist_motion(models, waist):
    mujoco, server, _ = models
    data = mujoco.MjData(server)
    angles = {"waist_yaw_joint": waist}
    for index, joint in enumerate(JOINTS):
        position = 0.05 * math.sin(index + 1)
        data.qpos[server.joint(joint.name).qposadr[0]] = position
        angles[joint.name] = joint.reference + joint.direction * position
    data.qpos[server.joint("waist_yaw_joint").qposadr[0]] = waist
    mujoco.mj_forward(server, data)
    tf = urdf_transforms(mujoco, selected_urdf_joints(True), angles)
    camera = server.site("camera").id
    np.testing.assert_allclose(tf["dancer_camera_optical_frame"][:3, 3],
                               data.site_xpos[camera] - data.xpos[server.body("torso").id], atol=1e-7)
    optical_axes = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    np.testing.assert_allclose(tf["dancer_camera_optical_frame"][:3, :3],
                               data.site_xmat[camera].reshape(3, 3) @ optical_axes, atol=1e-7)
    for joint in JOINTS:
        link = joint.name.removesuffix("_joint") + "_link"
        body = server.joint(joint.name).bodyid[0]
        # Original native references are rounded in MJCF, while URDF uses pi/2.
        np.testing.assert_allclose(tf[link][:3, 3], data.xpos[body] - data.xpos[server.body("torso").id], atol=1e-6)
        np.testing.assert_allclose(tf[link][:3, :3], data.xmat[body].reshape(3, 3), atol=1e-5)


def test_native_urdf_does_not_gain_a_waist():
    joints = selected_urdf_joints(False)
    assert not any(joint.get("name") == "waist_yaw_joint" for joint in joints)
    assert any(joint.get("name") == "torso_joint" for joint in joints)
