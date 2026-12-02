"""TCP framing and motion perceptions for the RCSSServerMJ agent connection."""

import math
import re
import socket
import struct
from dataclasses import dataclass, field

_LENGTH = struct.Struct("!I")
_MAX_FRAME_BYTES = 1024 * 1024
_MAX_NESTING = 32
_TOKEN = re.compile(r"\(|\)|[^\s()]+")
_TEAM_NAME = re.compile(r"[A-Za-z0-9_-]+")
SExpression = list["str | SExpression"]


class ProtocolError(ValueError):
    """A packet cannot be used as a motion perception."""


class ServerRejectedError(ProtocolError):
    """The server returned an explicit error."""


@dataclass(frozen=True)
class MotionPerception:
    """One server sample. Angular quantities on the wire are in degrees."""

    time_ns: int
    joints: dict[str, tuple[float, float]]
    orientation_wxyz: tuple[float, ...]
    gyro: tuple[float, ...]
    acceleration: tuple[float, ...]
    joint_efforts: dict[str, float] = field(default_factory=dict)


def init_message(team: str, player_number: int) -> str:
    if not _TEAM_NAME.fullmatch(team):
        raise ValueError("team must contain only ASCII letters, digits, underscores, or hyphens")
    if not 1 <= player_number <= 99:
        raise ValueError("player_number must be between 1 and 99 and fit the server's roster")
    return f"(init PiPlus {team} {player_number})"


def send_packet(connection: socket.socket, payload: str) -> None:
    data = payload.encode("ascii")
    connection.sendall(_LENGTH.pack(len(data)) + data)


def initial_beam_message(packet: str, pose: list[float]) -> str:
    """Encode only a configured placement, and only in the server's Initial state."""
    if len(pose) != 3 or not all(math.isfinite(value) for value in pose):
        raise ValueError("initial_beam needs finite x, y and yaw in degrees")
    games = [node for node in _expressions(packet) if node and node[0] == "GS"]
    if len(games) != 1 or _field(games[0], "s") != ["initial"]:
        raise ProtocolError("Configured initial beam requires server state Initial; no in-play teleport is allowed")
    return "(beam " + " ".join(f"{value:.9g}" for value in pose) + ")"


def _read_exact(connection: socket.socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise ConnectionError("server closed the agent connection")
        data.extend(chunk)
    return bytes(data)


def receive_packet(connection: socket.socket) -> str:
    (size,) = _LENGTH.unpack(_read_exact(connection, _LENGTH.size))
    if not 0 < size <= _MAX_FRAME_BYTES:
        raise ProtocolError(f"invalid TCP perception length: {size} bytes")
    try:
        return _read_exact(connection, size).decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ProtocolError("expected a UTF-8 symbolic perception packet") from exc


def _expressions(packet: str) -> SExpression:
    root: SExpression = []
    stack = [root]
    for match in _TOKEN.finditer(packet):
        token = match[0]
        if token == "(":
            if len(stack) >= _MAX_NESTING:
                raise ProtocolError("excessive S-expression nesting")
            child: SExpression = []
            stack[-1].append(child)
            stack.append(child)
        elif token == ")":
            if len(stack) == 1:
                raise ProtocolError("unexpected closing parenthesis")
            stack.pop()
        elif len(stack) == 1:
            raise ProtocolError("expected a top-level S-expression")
        else:
            stack[-1].append(token)
    if len(stack) != 1:
        raise ProtocolError("unclosed S-expression")
    return root


def _field(node: SExpression, key: str) -> SExpression:
    matches = [child for child in node[1:] if isinstance(child, list) and child and child[0] == key]
    if len(matches) != 1:
        raise ProtocolError(f"{node[0]} needs exactly one {key} field")
    return matches[0][1:]


def _numbers(node: SExpression, key: str, length: int) -> tuple[float, ...]:
    values = _field(node, key)
    if len(values) != length or not all(isinstance(value, str) for value in values):
        raise ProtocolError(f"{node[0]}.{key} needs {length} numeric value(s)")
    try:
        numbers = tuple(float(value) for value in values if isinstance(value, str))
    except ValueError as exc:
        raise ProtocolError(f"invalid number in {node[0]}.{key}") from exc
    if not all(math.isfinite(number) for number in numbers):
        raise ProtocolError(f"non-finite value in {node[0]}.{key}")
    return numbers


def _sensor_name(node: SExpression) -> str:
    values = _field(node, "n")
    if len(values) != 1 or not isinstance(values[0], str):
        raise ProtocolError(f"{node[0]}.n needs a sensor name")
    return values[0]


def parse_motion_perception(packet: str) -> MotionPerception:
    """Decode the time, joint feedback, and torso IMU from one packet."""
    timestamps: list[float] = []
    joints: dict[str, tuple[float, float]] = {}
    joint_efforts: dict[str, float] = {}
    torso_fields = {"quat": ("torso_quat", "q", 4), "GYR": ("torso_gyro", "rt", 3), "ACC": ("torso_acc", "a", 3)}
    torso: dict[str, tuple[float, ...]] = {}
    for node in _expressions(packet):
        if not isinstance(node, list) or not node or not isinstance(node[0], str):
            raise ProtocolError("perception without an expression name")
        tag = node[0]
        if tag.lower() == "error":
            raise ServerRejectedError(f"server rejected the agent or failed to encode a perception: {packet[:200]!r}")
        if tag == "time":
            timestamps.extend(_numbers(node, "now", 1))
        elif tag == "HJ":
            name = _sensor_name(node)
            if name in joints:
                raise ProtocolError(f"duplicate joint feedback for {name}")
            (position,) = _numbers(node, "ax", 1)
            (velocity,) = _numbers(node, "vx", 1)
            joints[name] = position, velocity
            if any(isinstance(child, list) and child and child[0] == "tau" for child in node[1:]):
                (joint_efforts[name],) = _numbers(node, "tau", 1)
        elif tag in torso_fields:
            sensor, field, length = torso_fields[tag]
            if _sensor_name(node) == sensor:
                if tag in torso:
                    raise ProtocolError(f"duplicate IMU feedback for {sensor}")
                torso[tag] = _numbers(node, field, length)

    missing = [sensor for tag, (sensor, _, _) in torso_fields.items() if tag not in torso]
    if not timestamps:
        missing.append("time.now")
    if not joints:
        missing.append("HJ joint feedback")
    if missing:
        raise ProtocolError(f"missing {', '.join(missing)}")
    if len(timestamps) != 1 or not 0 <= timestamps[0] < 2**31:
        raise ProtocolError("expected one non-negative simulation time in the ROS clock range")
    if not math.isclose(math.hypot(*torso["quat"]), 1.0, abs_tol=0.01):
        raise ProtocolError("torso orientation is not a unit quaternion")
    return MotionPerception(
        round(timestamps[0] * 1_000_000_000), joints, torso["quat"], torso["GYR"], torso["ACC"], joint_efforts
    )
