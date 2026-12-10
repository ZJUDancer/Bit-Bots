"""Check the actual model boundary, not just agreement of encoder and decoder."""

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from bitbots_mujoco_sim.rcssservermj_piplus import (
    JOINTS,
    MotorCommands,
    joint_feedback,
)
from bitbots_mujoco_sim.rcssservermj_protocol import parse_motion_perception

PACKAGE = Path(__file__).parents[1]
REPOSITORY = PACKAGE.parents[2]


@pytest.fixture
def models():
    mujoco = pytest.importorskip("mujoco")
    server_path = os.environ.get("MACAO_SERVER_MODEL")
    if server_path is None:
        pytest.skip("Set MACAO_SERVER_MODEL to the paired canonical server PiPlus robot.xml")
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


def test_server_preserves_native_dynamics_and_protocol_joint_coordinates(models):
    mujoco, server, native = models
    assert server.njnt == native.njnt == len(JOINTS) + 1
    assert server.nu == 3 * len(JOINTS)
    assert server.nexclude == native.nexclude
    for name in (
        "body_mass",
        "body_inertia",
        "body_ipos",
        "body_iquat",
        "body_pos",
        "body_quat",
        "jnt_axis",
        "jnt_range",
        "jnt_actfrcrange",
        "qpos0",
        "dof_damping",
        "dof_armature",
        "dof_frictionloss",
        "geom_friction",
        "geom_contype",
        "geom_conaffinity",
    ):
        np.testing.assert_allclose(getattr(server, name), getattr(native, name), err_msg=name)
    # The server uses exported/mirrored STL visuals. Their compiler-derived
    # mesh centres and bounding boxes may differ without changing collisions.
    # Compare the actual collision geometry, while keeping mass/inertia checks above.
    collision = (server.geom_contype != 0) | (server.geom_conaffinity != 0)
    for name in ("geom_pos", "geom_quat", "geom_size"):
        np.testing.assert_allclose(getattr(server, name)[collision], getattr(native, name)[collision], err_msg=name)
    data = mujoco.MjData(server)
    mujoco.mj_forward(server, data)
    commands = MotorCommands({joint.name: (3.0, 0.2) for joint in JOINTS}, 0.25)
    hinges = []
    for joint in JOINTS:
        model_joint = server.joint(joint.name)
        coordinate = data.qpos[model_joint.qposadr[0]]
        assert server.sensor(joint.sensor).objid[0] == model_joint.id
        assert server.sensor("d" + joint.sensor).objid[0] == model_joint.id
        for suffix in ("tau", "pos", "vel"):
            assert server.actuator(f"{joint.actuator}_{suffix}").trnid[0] == model_joint.id
        assert data.sensor(joint.sensor).data[0] == coordinate
        assert data.actuator(joint.actuator + "_pos").length[0] == coordinate
        hinges.append(f"(HJ (n {joint.sensor})(ax {math.degrees(coordinate)})(vx 0))")
    packet = "(time (now 0))(quat (n torso_quat)(q 1 0 0 0))"
    packet += "(GYR (n torso_gyro)(rt 0 0 0))(ACC (n torso_acc)(a 0 0 9.81))"
    positions, _, _ = joint_feedback(parse_motion_perception(packet + "".join(hinges)))
    commands.update([joint.name for joint in JOINTS], positions, [], [], 0.0)
    for joint, position in zip(JOINTS, positions, strict=True):
        assert f"({joint.actuator} {math.degrees(position):.9g} 0 3 0.2 0)" in commands.reply(0.0)
    assert server.body(server.site_bodyid[server.site("torso").id]).name == "torso"


@pytest.mark.parametrize("scale", [-0.05, 0.0, 0.05])
def test_camera_tf_matches_actual_server_with_joint_motion(models, scale):
    mujoco, server, native = models
    data = mujoco.MjData(server)
    angles = {}
    for index, joint in enumerate(JOINTS):
        address = server.joint(joint.name).qposadr[0]
        position = server.qpos0[address] + scale * math.sin(index + 1)
        data.qpos[address] = position
        angles[joint.name] = position
    mujoco.mj_forward(server, data)
    tf = urdf_transforms(mujoco, selected_urdf_joints(True), angles)
    camera = server.site("camera").id
    np.testing.assert_allclose(
        tf["dancer_camera_optical_frame"][:3, 3], data.site_xpos[camera] - data.xpos[server.body("torso").id], atol=1e-7
    )
    optical_axes = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    np.testing.assert_allclose(
        tf["dancer_camera_optical_frame"][:3, :3], data.site_xmat[camera].reshape(3, 3) @ optical_axes, atol=1e-7
    )
    for joint in JOINTS:
        link = joint.name.removesuffix("_joint") + "_link"
        body = server.joint(joint.name).bodyid[0]
        # Original native references are rounded in MJCF, while URDF uses pi/2.
        np.testing.assert_allclose(tf[link][:3, 3], data.xpos[body] - data.xpos[server.body("torso").id], atol=1e-6)
        np.testing.assert_allclose(tf[link][:3, :3], data.xmat[body].reshape(3, 3), atol=1e-5)


@pytest.mark.parametrize("symbolic", [False, True])
def test_urdf_does_not_gain_a_waist(symbolic):
    joints = selected_urdf_joints(symbolic)
    assert not any(joint.get("name") == "waist_yaw_joint" for joint in joints)
    assert any(joint.get("name") == "torso_joint" for joint in joints)


def test_simulation_uses_the_left_eye_offset():
    joints = {joint.get("name"): joint for joint in selected_urdf_joints(True)}
    simulation_eye = joints["dancer_camera_optical_joint"]
    left_eye = joints["camera_joint_left_uncalibrated"]
    right_eye = joints["camera_joint_right_uncalibrated"]
    assert simulation_eye.find("parent").get("link") == left_eye.find("parent").get("link")

    def position(joint):
        return np.fromstring(joint.find("origin").get("xyz"), sep=" ")

    np.testing.assert_array_equal(position(simulation_eye), position(left_eye))
    assert position(simulation_eye)[1] > position(right_eye)[1]


def test_rgbd_camera_contract_only_when_selected_server_provides_one(models):
    mujoco, server, native = models
    assert "rgbd" in {server.camera(index).name for index in range(server.ncam)}
    data = mujoco.MjData(server)
    mujoco.mj_forward(server, data)
    camera = server.site("camera").id
    optical_axes = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    rgbd = server.camera("rgbd").id
    native_rgbd = native.camera("head_camera").id
    np.testing.assert_allclose(server.cam_intrinsic[rgbd], native.cam_intrinsic[native_rgbd], atol=1e-9)
    np.testing.assert_array_equal(server.cam_resolution[rgbd], native.cam_resolution[native_rgbd])
    np.testing.assert_allclose(server.cam_pos[rgbd], native.cam_pos[native.camera("head_camera").id], atol=1e-9)
    np.testing.assert_allclose(data.site_xpos[camera], data.cam_xpos[rgbd], atol=1e-7)
    np.testing.assert_allclose(
        data.site_xmat[camera].reshape(3, 3) @ optical_axes,
        data.cam_xmat[rgbd].reshape(3, 3) @ np.diag([1, -1, -1]),
        atol=1e-7,
    )
