"""TCP framing and motion perceptions for the RCSSServerMJ agent connection."""

import math
import re
import socket
import struct
from dataclasses import dataclass, field

_LENGTH = struct.Struct("!I")
MAX_TEXT_FRAME_BYTES = 1024 * 1024
MAX_RGBD_FRAME_BYTES = 16 * 1024 * 1024
RGBD_MAGIC = b"RGBD"
_RGBD_HEADER = struct.Struct("<4sBBHdIHH5fIII")
_MAX_NESTING = 32
_TOKEN = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()]+')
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


@dataclass(frozen=True)
class RgbdFrame:
    name: str
    frame_id: int
    time_ns: int
    width: int
    height: int
    intrinsics: tuple[float, float, float, float]
    depth_scale: float
    rgb: bytes
    depth: bytes


def init_message(team: str, player_number: int) -> str:
    if not _TEAM_NAME.fullmatch(team):
        raise ValueError("team must contain only ASCII letters, digits, underscores, or hyphens")
    if not 1 <= player_number <= 99:
        raise ValueError("player_number must be between 1 and 99 and fit the server's roster")
    return f"(init PiPlus {team} {player_number})"


def send_packet(connection: socket.socket, payload: str) -> None:
    data = payload.encode("ascii")
    connection.sendall(_LENGTH.pack(len(data)) + data)


def initial_beam_message(packet: str, pose: list[float], *, team: str | None = None) -> str:
    """Encode the configured Initial pose. RCSSServerMJ accepts world y on the wire."""
    if len(pose) != 3 or not all(math.isfinite(value) for value in pose):
        raise ValueError("initial_beam needs finite x, y and yaw in degrees")
    games = [node for node in parse_sexpressions(packet) if node and node[0] == "GS"]
    if len(games) != 1 or _field(games[0], "s") != ["initial"]:
        raise ProtocolError("Configured initial beam requires server state Initial; no in-play teleport is allowed")
    x, y, yaw = pose
    if team is not None:
        if not team_is_left(games[0], team):
            y = -y
    return f"(beam {x:.9g} {y:.9g} {yaw:.9g})"


def _read_exact(connection: socket.socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise ConnectionError("server closed the agent connection")
        data.extend(chunk)
    return bytes(data)


def receive_payload(connection: socket.socket, max_bytes: int = MAX_TEXT_FRAME_BYTES) -> bytes:
    (size,) = _LENGTH.unpack(_read_exact(connection, _LENGTH.size))
    if not 0 < size <= max_bytes:
        raise ProtocolError(f"invalid TCP perception length: {size} bytes")
    return _read_exact(connection, size)


def decode_perception(payload: bytes) -> str:
    if len(payload) > MAX_TEXT_FRAME_BYTES:
        raise ProtocolError(f"invalid text perception length: {len(payload)} bytes")
    try:
        return payload.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ProtocolError("expected a UTF-8 perception packet") from exc


def receive_packet(connection: socket.socket) -> str:
    return decode_perception(receive_payload(connection))


def parse_sexpressions(packet: str) -> list[SExpression]:
    """Read the server's concatenated text expressions, preserving quoted atoms."""
    roots: list[SExpression] = []
    stack: list[SExpression] = []
    for match in _TOKEN.finditer(packet):
        token = match[0]
        if token == "(":
            if len(stack) >= _MAX_NESTING:
                raise ProtocolError("excessive S-expression nesting")
            child: SExpression = []
            if stack:
                stack[-1].append(child)
            else:
                roots.append(child)
            stack.append(child)
        elif token == ")":
            if not stack:
                raise ProtocolError("unexpected closing parenthesis")
            stack.pop()
        elif not stack:
            raise ProtocolError("expected a top-level S-expression")
        else:
            stack[-1].append(token)
    if stack:
        raise ProtocolError("unclosed S-expression")
    return roots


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


def rgbd_announcements(packet: str) -> set[tuple[str, int]]:
    """Read the camera and frame IDs announcing separate binary TCP payloads."""
    frames = set()
    for node in parse_sexpressions(packet):
        if not node or node[0] != "RGBD":
            continue
        name = _sensor_name(node)
        frame = _field(node, "f")
        if len(frame) != 1 or not isinstance(frame[0], str) or not re.fullmatch(r"[0-9]{1,10}", frame[0]):
            raise ProtocolError("invalid RGB-D frame ID in announcement")
        frame_id = int(frame[0])
        if frame_id >= 2**32 or (name, frame_id) in frames:
            raise ProtocolError("invalid or duplicate RGB-D frame ID in announcement")
        frames.add((name, frame_id))
    return frames


def parse_rgbd(payload: bytes) -> RgbdFrame:
    """Decode RCSSServerMJ RGB-D v1 with RGB8 and registered uint16 depth."""
    if len(payload) < _RGBD_HEADER.size:
        raise ProtocolError("truncated RGB-D header")
    # RGB-D v1 header is little-endian. The four-byte outer TCP length is big-endian.
    (
        magic,
        version,
        flags,
        header_size,
        timestamp,
        frame_id,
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
    ) = _RGBD_HEADER.unpack_from(payload)
    if (magic, version, flags) != (RGBD_MAGIC, 1, 3):
        raise ProtocolError("expected RGB-D v1 with RGB8 and depth")
    if not width or not height or not name_size or header_size != _RGBD_HEADER.size + name_size:
        raise ProtocolError("invalid RGB-D dimensions or header size")
    if rgb_size != width * height * 3 or depth_size != width * height * 2:
        raise ProtocolError("invalid RGB-D image sizes")
    if len(payload) != header_size + rgb_size + depth_size:
        raise ProtocolError("RGB-D payload length does not match the header")
    if not all(math.isfinite(value) for value in (timestamp, fx, fy, cx, cy, scale)) or min(fx, fy, scale) <= 0:
        raise ProtocolError("invalid RGB-D timestamp or calibration")
    if not 0 <= timestamp < 2**31:
        raise ProtocolError("RGB-D capture time is outside the ROS timestamp range")
    time_ns = round(timestamp * 10**9)
    if time_ns >= 2**31 * 10**9:
        raise ProtocolError("RGB-D capture time is outside the ROS timestamp range")
    try:
        name = payload[_RGBD_HEADER.size : header_size].decode("ascii")
    except UnicodeDecodeError as exc:
        raise ProtocolError("invalid RGB-D camera name") from exc
    depth_offset = header_size + rgb_size
    return RgbdFrame(
        name=name,
        frame_id=frame_id,
        time_ns=time_ns,
        width=width,
        height=height,
        intrinsics=(fx, fy, cx, cy),
        depth_scale=scale,
        rgb=payload[header_size:depth_offset],
        depth=payload[depth_offset:],
    )


def parse_motion_perception(packet: str) -> MotionPerception:
    """Decode the time, joint feedback, and torso IMU from one packet."""
    timestamps: list[float] = []
    joints: dict[str, tuple[float, float]] = {}
    joint_efforts: dict[str, float] = {}
    torso_fields = {"quat": ("torso_quat", "q", 4), "GYR": ("torso_gyro", "rt", 3), "ACC": ("torso_acc", "a", 3)}
    torso: dict[str, tuple[float, ...]] = {}
    for node in parse_sexpressions(packet):
        if not node or not isinstance(node[0], str):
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


def team_is_left(game: SExpression, team: str) -> bool:
    """Canonical HOME begins left; phase changes swap sides, not identities."""
    records = [n for n in game[1:] if isinstance(n, list) and n and n[0] == "TI"]
    own = [i for i, n in enumerate(records) if _field(n, "n") == [team]]
    phases = {"first_half": False, "second_half": True, "first_extra_half": False, "second_extra_half": True}
    phase = _field(game, "gp")
    if len(records) != 2 or len(own) != 1 or len(phase) != 1 or not isinstance(phase[0], str) or phase[0] not in phases:
        raise ProtocolError("Placement needs two HOME/AWAY records and a regular game phase")
    return (own[0] == 0) != phases[phase[0]]


def receive_rgbd_cycle(
    connection: socket.socket,
    packet: str,
    sensor_time_ns: int,
    last_capture_ns: int | None,
    sensor_name: str,
) -> tuple[list[RgbdFrame], int | None]:
    """Consume every announced frame before the caller can acknowledge the cycle."""
    pending = rgbd_announcements(packet)
    frames = []
    for _ in range(len(pending)):
        frame = parse_rgbd(receive_payload(connection, MAX_RGBD_FRAME_BYTES))
        key = (frame.name, frame.frame_id)
        if key not in pending or frame.name != sensor_name:
            raise ProtocolError("RGB-D frame does not match this cycle's announcements")
        pending.remove(key)
        if last_capture_ns is not None and frame.time_ns <= last_capture_ns:
            raise ProtocolError("RGB-D capture timestamp did not increase")
        if frame.time_ns > sensor_time_ns:
            raise ProtocolError("RGB-D capture is newer than its sensor delivery")
        last_capture_ns = frame.time_ns
        frames.append(frame)
    return frames, last_capture_ns
