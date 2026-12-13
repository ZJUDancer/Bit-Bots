"""Motion mapping between the RCSSServerMJ PiPlus and the Bit-Bots Pi Plus."""

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from bitbots_mujoco_sim.rcssservermj_protocol import MotionPerception, ProtocolError

PIPLUS_RGBD_SENSOR = "rgbd"
PIPLUS_LEFT_EYE_FRAME = "dancer_camera_optical_frame"


@dataclass(frozen=True)
class JointMapping:
    name: str
    sensor: str
    actuator: str


# One canonical PiPlus model, using Bit-Bots native joint coordinates.
JOINTS = tuple(
    JointMapping(name + "_joint", "q_" + name, name)
    for name in (
        "head_yaw",
        "head_pitch",
        "r_shoulder_pitch",
        "r_shoulder_roll",
        "r_upper_arm",
        "r_elbow",
        "l_shoulder_pitch",
        "l_shoulder_roll",
        "l_upper_arm",
        "l_elbow",
        "r_hip_pitch",
        "r_hip_roll",
        "r_thigh",
        "r_calf",
        "r_ankle_pitch",
        "r_ankle_roll",
        "l_hip_pitch",
        "l_hip_roll",
        "l_thigh",
        "l_calf",
        "l_ankle_pitch",
        "l_ankle_roll",
    )
)


def joint_feedback(
    frame: MotionPerception, joints: Sequence[JointMapping] = JOINTS
) -> tuple[list[float], list[float], list[float]]:
    """Return native joint positions, velocities, and available efforts in rad, rad/s, and Nm."""
    expected_sensors = {joint.sensor for joint in joints}
    missing = expected_sensors - frame.joints.keys()
    if missing:
        raise ProtocolError(f"PiPlus joint feedback missing: {', '.join(sorted(missing))}")
    unexpected = frame.joints.keys() - expected_sensors
    if unexpected:
        raise ProtocolError(
            f"Unexpected PiPlus joint feedback: {', '.join(sorted(unexpected))}. Load the native Pi Plus model."
        )
    positions, velocities = [], []
    for joint in joints:
        position, velocity = frame.joints[joint.sensor]
        positions.append(math.radians(position))
        velocities.append(math.radians(velocity))
    # JointState requires every effort to match its joint by index, or an empty array.
    efforts = (
        [frame.joint_efforts[joint.sensor] for joint in joints]
        if all(joint.sensor in frame.joint_efforts for joint in joints)
        else []
    )
    return positions, velocities, efforts


@dataclass(frozen=True)
class PositionTarget:
    position_deg: float
    kp: float
    kd: float
    expires_at: float


class MotorCommands:
    """Keep the latest command independently for each joint.

    The HCM can publish partial messages for different parts of the robot.
    RCSSServerMJ keeps the last gains until another action changes them.
    """

    def __init__(
        self,
        default_gains: Mapping[str, tuple[float, float]],
        timeout: float,
        joints: Sequence[JointMapping] = JOINTS,
    ):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("command_timeout must be a finite positive duration")
        self._by_name = {joint.name: joint for joint in joints}
        if self._by_name.keys() - default_gains.keys():
            raise ValueError("native MuJoCo model is missing default gains for PiPlus joints")
        self._default_gains = default_gains
        self._timeout = timeout
        self._targets: dict[str, PositionTarget] = {}
        self._enabled: set[str] = set()
        self._startup_deadline: float | None = None
        self._received_command = False

    def reset(self) -> None:
        """Forget pre-placement targets and require a new controller command."""
        self._targets.clear()
        self._enabled.clear()
        self._startup_deadline = None
        self._received_command = False

    def update(
        self,
        names: Sequence[str],
        positions: Sequence[float],
        kp: Sequence[float],
        kd: Sequence[float],
        received: float,
    ) -> None:
        """Validate a JointCommand before changing any controller state."""
        updates = self._position_targets(names, positions, kp, kd, received + self._timeout)
        if updates:
            if self._startup_deadline is not None:
                self._targets.clear()
                self._startup_deadline = None
            self._received_command = True
            self._targets.update(updates)

    def hold_initial_pose(self, positions: Sequence[float], now: float, duration: float) -> bool:
        """Hold the first measured pose until the HCM sends a command."""
        if self._received_command or self._startup_deadline is not None:
            return False
        self._startup_deadline = now + duration
        self._targets = self._position_targets(tuple(self._by_name), positions, (), (), self._startup_deadline)
        return True

    def startup_hold_expired(self, now: float) -> bool:
        return self._startup_deadline is not None and now >= self._startup_deadline

    def _position_targets(
        self,
        names: Sequence[str],
        positions: Sequence[float],
        kp: Sequence[float],
        kd: Sequence[float],
        expires_at: float,
    ) -> dict[str, PositionTarget]:
        if len(names) != len(positions) or len(kp) > len(names) or len(kd) > len(names):
            raise ValueError("joint command arrays do not match joint_names")
        if len(set(names)) != len(names):
            raise ValueError("joint command contains duplicate joint names")

        updates = {}
        for index, (name, position) in enumerate(zip(names, positions, strict=True)):
            joint = self._by_name.get(name)
            if joint is None:
                raise ValueError(f"unsupported PiPlus joint in command: {name!r}")
            if not math.isfinite(position):
                raise ValueError(f"non-finite position for {name}")
            position_deg = math.degrees(position)
            pgain = kp[index] if index < len(kp) else self._default_gains[name][0]
            dgain = kd[index] if index < len(kd) else self._default_gains[name][1]
            if not all(math.isfinite(value) for value in (position_deg, pgain, dgain)):
                raise ValueError(f"non-finite position or gain for {name}")
            updates[joint.actuator] = PositionTarget(
                position_deg,
                pgain if pgain > 0 else self._default_gains[name][0],
                dgain if dgain > 0 else self._default_gains[name][1],
                expires_at,
            )
        return updates

    def reply(self, now: float, *, valid_feedback: bool = True) -> str:
        """Encode this cycle's position targets and release stale actuators."""
        if valid_feedback:
            self._targets = {actuator: target for actuator, target in self._targets.items() if now < target.expires_at}
        else:
            self._targets.clear()

        active = set(self._targets)
        actions = [
            f"({actuator} {target.position_deg:.9g} 0 {target.kp:.9g} {target.kd:.9g} 0)"
            for actuator, target in self._targets.items()
        ]
        actions.extend(f"({actuator} 0 0 0 0 0)" for actuator in sorted(self._enabled - active))
        self._enabled = active
        actions.append("(syn)")
        return "".join(actions)
