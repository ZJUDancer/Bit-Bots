"""Phase-scoped Initial placement; absolute pose is used only for confirmation."""

import math
from collections.abc import Sequence
from dataclasses import dataclass

import mujoco
import numpy as np

from .rcssservermj_protocol import (
    MotionPerception,
    ProtocolError,
    _field,
    _numbers,
    initial_beam_message,
    parse_sexpressions,
    team_is_left,
)


@dataclass(frozen=True)
class PlacementUpdate:
    phase_changed: bool = False
    waiting: bool = False
    beam: str = ""
    confirmed: bool = False


class InitialPlacement:
    def __init__(self, team: str, pose: Sequence[float]):
        self.team, self.pose = team, tuple(pose)
        self.phase: str | None = None
        self.sent_at: int | None = None
        self.complete = False

    def update(self, packet: str, sample: MotionPerception) -> PlacementUpdate:
        if not self.pose:
            return PlacementUpdate()
        roots = parse_sexpressions(packet)
        games = [n for n in roots if n and n[0] == "GS"]
        if len(games) != 1:
            raise ProtocolError("Initial placement needs one GS")
        game = games[0]
        (phase,) = _field(game, "gp")
        (state,) = _field(game, "s")
        changed = phase != self.phase
        if changed:
            self.phase, self.sent_at, self.complete = phase, None, False
            if phase == "penalty_shootout":
                raise ProtocolError("PiPlus penalty-shootout placement has not been validated")
            if state != "initial":
                raise ProtocolError("Configured placement requires joining during Initial, not live play")
        if self.complete:
            return PlacementUpdate(phase_changed=changed)
        if state != "initial":
            raise ProtocolError("Initial ended before the configured placement was confirmed")
        if self.sent_at is None:
            self.sent_at = sample.time_ns
            return PlacementUpdate(changed, waiting=True, beam=initial_beam_message(packet, self.pose, team=self.team))
        if sample.time_ns <= self.sent_at:
            return PlacementUpdate(waiting=True)
        if sample.time_ns - self.sent_at > 2_000_000_000:
            raise ProtocolError("Initial placement confirmation exceeded its simulation-time deadline")
        positions = [n for n in roots if n and n[0] == "pos" and _field(n, "n") == ["torso_pos"]]
        if len(positions) != 1:
            raise ProtocolError("Placement confirmation requires the server torso_pos observation")
        xyz = _numbers(positions[0], "p", 3)
        left = team_is_left(game, self.team)
        x, y, angle = self.pose
        expected = (-abs(x), y, math.radians(angle)) if left else (abs(x), -y, math.radians(angle) + math.pi)
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, np.array(sample.orientation_wxyz))
        yaw = math.atan2(rotation[3], rotation[0])
        if (
            math.hypot(xyz[0] - expected[0], xyz[1] - expected[1]) < 0.1
            and abs(math.remainder(yaw - expected[2], 2 * math.pi)) < 0.1
        ):
            self.complete = True
            return PlacementUpdate(confirmed=True)
        return PlacementUpdate(waiting=True)
