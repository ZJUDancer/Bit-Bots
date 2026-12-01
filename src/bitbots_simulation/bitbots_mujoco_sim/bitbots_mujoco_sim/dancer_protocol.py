"""Text protocol for the Dancer PiPlus."""

import math
import re
import struct
from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation
from socket import socket

# Dancer feedback name, Bit-Bots joint stem, direction, and PiPlus XML reference angle.
JOINTS = (
    ("q_llj1", "l_hip_pitch", 1, 0.0),
    ("q_rlj1", "r_hip_pitch", -1, 0.0),
    ("q_llj2", "l_hip_roll", 1, 0.0),
    ("q_rlj2", "r_hip_roll", 1, 0.0),
    ("q_llj3", "l_thigh", -1, 0.0),
    ("q_rlj3", "r_thigh", -1, 0.0),
    ("q_llj4", "l_calf", -1, 0.0),
    ("q_rlj4", "r_calf", 1, 0.0),
    ("q_llj5", "l_ankle_pitch", 1, 0.0),
    ("q_rlj5", "r_ankle_pitch", -1, 0.0),
    ("q_llj6", "l_ankle_roll", 1, 0.0),
    ("q_rlj6", "r_ankle_roll", 1, 0.0),
    ("q_laj1", "l_shoulder_pitch", 1, -1.5708),
    ("q_raj1", "r_shoulder_pitch", -1, 1.5708),
    ("q_laj2", "l_shoulder_roll", 1, -1.5708),
    ("q_raj2", "r_shoulder_roll", 1, 1.5708),
    ("q_laj3", "l_upper_arm", -1, 0.0),
    ("q_raj3", "r_upper_arm", -1, 0.0),
    ("q_laj4", "l_elbow", 1, 0.0),
    ("q_raj4", "r_elbow", -1, 0.0),
    ("q_hj1", "head_yaw", 1, 0.0),
    ("q_hj2", "head_pitch", 1, 0.0),
)
JOINT_NAMES = [stem + "_joint" for _, stem, _, _ in JOINTS]
PERCEPTORS = {"time", "HJ", "quat", "GYR", "ACC"}
MAX_FRAME_BYTES = 4 * 1024 * 1024
RGBD_HEADER = struct.Struct("<4sBBHdIHH5fIII")


@dataclass
class Perception:
    sec: int
    nanosec: int
    position: list[float]
    velocity: list[float]
    effort: list[float]
    orientation: tuple[float, ...]
    angular_velocity: tuple[float, ...]
    linear_acceleration: tuple[float, ...]
    rgbd: tuple[tuple[str, int], ...] = ()


LEG_LIMITS = (
    (-3.12, 2.94),
    (-3.12, 2.94),
    (-0.17, 3.14),
    (-3.14, 0.17),
    (-2.87, 2.87),
    (-2.87, 2.87),
    (-2.14, 2.35),
    (-2.14, 2.35),
    (-0.92, 0.97),
    (-0.92, 0.97),
    (-0.78, 0.78),
    (-0.78, 0.78),
)
UPPER_LIMITS = (
    (-4.18, 1.04),
    (-4.18, 1.04),
    (-0.13, 3.14),
    (-3.14, 0.13),
    (-2.16, 2.16),
    (-2.16, 2.16),
    (-2.0, 2.0),
    (-2.0, 2.0),
)
SHOULDER_PITCH_TURNS = {"l_shoulder_pitch_joint": math.tau, "r_shoulder_pitch_joint": -math.tau}


def motor_table(joints, limits, kp, kd):
    return {
        stem + "_joint": (sensor[2:].replace("j", "e"), sign, offset, bounds, kp, kd)
        for (sensor, stem, sign, offset), bounds in zip(joints, limits, strict=True)
    }


LEG_CONTROL = motor_table(JOINTS[:12], LEG_LIMITS, 100.0, 1.0)
HEAD_YAW_CONTROL = motor_table(JOINTS[20:21], ((-1.43, 1.43),), 6.0, 0.6)
UPPER_BODY_CONTROL = motor_table(JOINTS[12:20], UPPER_LIMITS, 30.0, 0.6)
UPPER_BODY_CONTROL.update(motor_table(JOINTS[21:], ((-1.23, 1.01),), 6.0, 0.6))


def joint_action_parts(
    joint_names: Sequence[str],
    positions: Sequence[float],
    kp: Sequence[float],
    kd: Sequence[float],
    *,
    head_yaw: bool,
    legs: bool,
    upper_body: bool = False,
) -> dict[str, bytes]:
    """Encode enabled PiPlus joint targets using Bit-Bots position-control semantics."""
    controls = {}
    if head_yaw:
        controls.update(HEAD_YAW_CONTROL)
    if legs:
        controls.update(LEG_CONTROL)
    if upper_body:
        controls.update(UPPER_BODY_CONTROL)
    indices = [index for index, name in enumerate(joint_names) if name in controls]
    if not indices:
        return {}
    selected_names = [joint_names[index] for index in indices]
    if len(set(selected_names)) != len(indices) or len(positions) != len(joint_names):
        raise ValueError(f"Invalid Dancer joint command layout for {selected_names}")

    actions = {}
    for index in indices:
        name = joint_names[index]
        motor, direction, offset, limits, default_kp, default_kd = controls[name]
        position = direction * (positions[index] - offset)
        proportional = kp[index] if index < len(kp) else 0.0
        derivative = kd[index] if index < len(kd) else 0.0
        if not all(math.isfinite(value) for value in (position, proportional, derivative)):
            raise ValueError(f"Non-finite Dancer target or gain for {name}")
        if name in SHOULDER_PITCH_TURNS:
            # The Dancer joint range spans less than one turn, so at most one equivalent target is legal.
            position = (position - limits[0]) % math.tau + limits[0]
        if not limits[0] <= position <= limits[1]:
            raise ValueError(
                f"Dancer target for {name} is outside the PiPlus joint range: "
                f"target={position:.4f} rad, allowed=[{limits[0]:.4f}, {limits[1]:.4f}] rad (Dancer coordinates)"
            )
        proportional = proportional if proportional > 0 else default_kp
        derivative = derivative if derivative > 0 else default_kd
        actions[motor] = f"({motor} {math.degrees(position):.9g} 0 {proportional:.9g} {derivative:.9g} 0)".encode(
            "ascii"
        )
    return actions


def joint_actions(
    joint_names: Sequence[str],
    positions: Sequence[float],
    kp: Sequence[float],
    kd: Sequence[float],
    *,
    head_yaw: bool,
    legs: bool,
    upper_body: bool = False,
) -> bytes:
    return b"".join(
        joint_action_parts(
            joint_names,
            positions,
            kp,
            kd,
            head_yaw=head_yaw,
            legs=legs,
            upper_body=upper_body,
        ).values()
    )


def head_yaw_action(
    joint_names: Sequence[str], positions: Sequence[float], kp: Sequence[float], kd: Sequence[float]
) -> bytes:
    return joint_actions(joint_names, positions, kp, kd, head_yaw=True, legs=False)


def send_frame(connection: socket, payload: bytes) -> None:
    connection.sendall(len(payload).to_bytes(4, "big") + payload)


def _receive_exact(connection: socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise ConnectionError("Dancer closed the TCP stream")
        data.extend(chunk)
    return bytes(data)


def receive_frame(connection: socket) -> bytes:
    size = int.from_bytes(_receive_exact(connection, 4), "big")
    if not 0 < size <= MAX_FRAME_BYTES:
        raise ConnectionError(f"Invalid Dancer text frame length: {size}")
    return _receive_exact(connection, size)


def _expressions(text: str) -> Iterator[tuple[str, str]]:
    """Yield the name and body of each top-level S-expression."""
    depth = 0
    start = 0
    for index, char in enumerate(text):
        if char == "(":
            if depth == 0:
                start = index + 1
            depth += 1
        elif char == ")":
            if depth == 0:
                raise ValueError("Unexpected closing parenthesis in Dancer perception")
            depth -= 1
            if depth == 0:
                match = re.fullmatch(r"\s*([^\s()]+)(.*)", text[start:index], re.DOTALL)
                if match is None:
                    raise ValueError("Empty Dancer perception expression")
                yield match.group(1), match.group(2)
        elif depth == 0 and not char.isspace():
            raise ValueError("Unexpected text outside a Dancer perception expression")
    if depth:
        raise ValueError("Unclosed Dancer perception expression")


def _numbers(fields: dict[str, list[str]], key: str, count: int) -> tuple[float, ...]:
    values = tuple(float(token) for token in fields[key])
    if len(values) != count or not all(math.isfinite(value) for value in values):
        raise ValueError(f"Invalid {key} field")
    return values


@dataclass
class RGBDFrame:
    name: str
    frame: int
    sec: int
    nanosec: int
    width: int
    height: int
    intrinsics: tuple[float, float, float, float]
    depth_scale: float
    rgb: bytes
    depth: bytes


def parse_rgbd(payload: bytes) -> RGBDFrame:
    if len(payload) < RGBD_HEADER.size:
        raise ValueError("Truncated Dancer RGB-D header")
    (
        magic,
        version,
        flags,
        header_size,
        stamp,
        frame,
        width,
        height,
        fx,
        fy,
        cx,
        cy,
        scale,
        rgb_size,
        depth_size,
        name_size,
    ) = RGBD_HEADER.unpack_from(payload)
    if magic != b"RGBD" or version != 1 or flags != 3:
        raise ValueError("Expected Dancer RGB-D v1 with RGB and depth")
    if not width or not height or not name_size or header_size != RGBD_HEADER.size + name_size:
        raise ValueError("Invalid Dancer RGB-D dimensions or header size")
    if rgb_size != 3 * width * height or depth_size != 2 * width * height:
        raise ValueError("Invalid Dancer RGB-D image sizes")
    if len(payload) != header_size + rgb_size + depth_size:
        raise ValueError("Dancer RGB-D payload size mismatch")
    if not all(map(math.isfinite, (stamp, fx, fy, cx, cy, scale))) or min(fx, fy, scale) <= 0:
        raise ValueError("Invalid Dancer RGB-D timestamp or calibration")
    if not 0 <= stamp < 2**31:
        raise ValueError("Dancer RGB-D timestamp is outside the ROS timestamp range")
    sec, nanosec = divmod(round(stamp * 10**9), 10**9)
    if sec >= 2**31:
        raise ValueError("Rounded Dancer RGB-D timestamp is outside the ROS timestamp range")
    name = payload[RGBD_HEADER.size : header_size].decode("ascii")
    return RGBDFrame(
        name,
        frame,
        sec,
        nanosec,
        width,
        height,
        (fx, fy, cx, cy),
        scale,
        payload[header_size : header_size + rgb_size],
        payload[header_size + rgb_size :],
    )


def parse_perception(payload: bytes) -> Perception:
    records = {}
    rgbd = []
    for kind, body in _expressions(payload.decode("utf-8")):
        if kind == "RGBD":
            fields = dict(_expressions(body))
            name = fields.get("n", "").strip()
            frame = fields.get("f", "").strip()
            if not name or not frame.isascii() or not frame.isdecimal() or len(frame) > 10 or int(frame) >= 2**32:
                raise ValueError("Invalid Dancer RGB-D announcement")
            rgbd.append((name, int(frame)))
            continue
        if kind not in PERCEPTORS:
            continue
        fields = {}
        for field, value in _expressions(body):
            if field in fields:
                raise ValueError(f"Duplicate {kind}.{field} field")
            fields[field] = value.split()
        name = ()
        if kind != "time":
            name = tuple(fields.get("n", ()))
            if len(name) != 1:
                raise ValueError(f"Invalid {kind}.n field")
        key = (kind, *name)
        if key in records:
            raise ValueError(f"Duplicate Dancer perception {key}")
        records[key] = fields

    try:
        (time_value,) = records[("time",)]["now"]
        seconds = Decimal(time_value)
        if not seconds.is_finite() or not 0 <= seconds < 2**31:
            raise ValueError("Dancer time is outside the ROS timestamp range")
        sec, nanosec = divmod(round(seconds * 10**9), 10**9)
        if sec >= 2**31:
            raise ValueError("Rounded Dancer time is outside the ROS timestamp range")

        position, velocity, effort = [], [], []
        for sensor, stem, sign, reference in JOINTS:
            fields = records["HJ", sensor]
            angle = reference + sign * math.radians(_numbers(fields, "ax", 1)[0])
            if stem.endswith("shoulder_pitch"):
                # Select the equivalent angle nearest the center of the Bit-Bots pitch range.
                angle = math.remainder(angle, math.tau)
            position.append(angle)
            velocity.append(sign * math.radians(_numbers(fields, "vx", 1)[0]))
            if "tau" in fields:
                effort.append(sign * _numbers(fields, "tau", 1)[0])
        if effort and len(effort) != len(JOINTS):
            raise ValueError("Dancer supplied effort for only some joints")

        orientation = _numbers(records["quat", "torso_quat"], "q", 4)
        norm = math.hypot(*orientation)
        if not 0.99 <= norm <= 1.01:
            raise ValueError(f"Invalid Dancer torso quaternion norm: {norm}")
        angular_velocity = _numbers(records["GYR", "torso_gyro"], "rt", 3)
        linear_acceleration = _numbers(records["ACC", "torso_acc"], "a", 3)
    except KeyError as error:
        raise ValueError(f"Missing Dancer perception field: {error}") from error
    except InvalidOperation as error:
        raise ValueError("Invalid Dancer timestamp") from error

    return Perception(
        sec,
        nanosec,
        position,
        velocity,
        effort,
        tuple(value / norm for value in orientation),
        tuple(map(math.radians, angular_velocity)),
        linear_acceleration,
        tuple(rgbd),
    )
