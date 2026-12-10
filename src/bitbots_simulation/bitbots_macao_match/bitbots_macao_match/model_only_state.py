"""Decode the baseline server without inventing GameController-only fields.

Wire authority: soccer_perceptions.py and play_mode.py in the paired server.
This is deliberately separate from the legacy TI/RI decoder.
"""

import math
from dataclasses import dataclass

from bitbots_macao_vision.protocol import parse

from bitbots_macao_match.game_state import field, integer

# (main state, set play, restart side). Goal pauses stop play; they are not
# free kicks for the team that scored. Offside names identify the restart owner
# in SoccerReferee.offsite(), despite the ambiguous PlayMode docstrings.
MODES = {
    "Initial": (0, 0, None),
    "BeforeKickOff": (0, 0, None),
    "Ready": (1, 0, None),
    "KickOff_Left": (3, 0, 0),
    "KickOff_Right": (3, 0, 1),
    "PlayOn": (3, 0, None),
    "Goal_Left": (0, 0, None),
    "Goal_Right": (0, 0, None),
    "GameOver": (4, 0, None),
}
for _prefix, _set_play in (
    ("KickIn", 4),
    ("corner_kick", 6),
    ("goal_kick", 5),
    ("indirect_free_kick", 2),
    ("direct_free_kick", 1),
    ("penalty_kick", 3),
    ("penalty_shoot", 3),
    ("offside", 2),
):
    for _side, _number in (("left", 0), ("right", 1)):
        _suffix = _side.title() if _prefix == "KickIn" else _side
        MODES[f"{_prefix}_{_suffix}"] = (3, _set_play, _number)


def _finite(value, name):
    result = float(value)
    if not math.isfinite(result) or result < 0:
        raise ValueError(f"Invalid {name}: {value!r}")
    return result


@dataclass(frozen=True)
class ModelOnlyState:
    stamp: float
    play_time: float
    play_mode: str
    teams: tuple[str | None, str | None]
    scores: tuple[int, int]
    set_play_stopped: bool
    kickoff_side: int | None
    penalized: bool
    penalty_seconds: float

    @property
    def main_state(self):
        return MODES[self.play_mode][0]

    @property
    def set_play(self):
        return MODES[self.play_mode][1]

    @property
    def restart_side(self):
        return self.kickoff_side if self.play_mode == "Ready" else MODES[self.play_mode][2]

    @property
    def stopped(self):
        return self.set_play_stopped or self.main_state in (0, 2, 4)

    def behavior_fields(self, identity):
        """Project only facts used by behavior; do not construct a full GameState.

        Pen describes an off-field sit-out, so it is never an in-place penalty.
        The no-owner value follows GameStatusCapsule's existing public contract.
        """
        if set(self.teams) != {identity.team, identity.opponent}:
            raise ValueError("Waiting for configured own and opponent team names in GS")
        own = self.teams.index(identity.team)
        ids = {identity.team: identity.team_id, identity.opponent: identity.opponent_id}
        owner = self.restart_side
        return {
            "stamp": self.stamp,
            "play_mode": self.play_mode,
            "main_state": self.main_state,
            "set_play": self.set_play,
            "kicking_team": 255 if owner is None else ids[self.teams[owner]],
            "own_score": self.scores[own],
            "rival_score": self.scores[1 - own],
            "stopped": self.stopped,
            "penalized": self.penalized,
            "penalized_in_place": False,
        }


def decode_model_only_state(text):
    """Return native facts, or None for a perception without GS.

    Missing Pen is rejected: its omission must never release a penalized player.
    Half, clocks remaining, cards, penalty reason, team roster and message
    budget are absent from this wire format and are not represented here.
    """
    roots = parse(text)

    def one(tag):
        matches = [node for node in roots if node and node[0] == tag]
        if len(matches) != 1:
            raise ValueError(f"Expected one {tag} per perception")
        return matches[0]

    if not any(node and node[0] == "GS" for node in roots):
        return None
    game = one("GS")
    stamp = _finite(field(one("time"), "now")[0], "simulation timestamp")
    if stamp >= 2**31:
        raise ValueError("Simulation timestamp exceeds ROS time range")
    play_time = _finite(field(game, "t")[0], "play time")
    mode = field(game, "pm")[0]
    if mode not in MODES:
        raise ValueError(f"Unsupported play mode: {mode!r}")
    teams = tuple(None if (value := field(game, tag, optional=True)) is None else value[0] for tag in ("tl", "tr"))
    if teams[0] is not None and teams[0] == teams[1]:
        raise ValueError("Server team names must differ")
    scores = tuple(integer(field(game, tag)[0], 0, 255) for tag in ("sl", "sr"))
    stopped = bool(integer(field(game, "st")[0], 0, 1))
    kickoff = integer(field(game, "ko")[0], -1, 1)
    expected_side = MODES[mode][2]
    if mode.startswith("KickOff_") and kickoff != expected_side:
        raise ValueError("Kickoff owner conflicts with play mode")
    if mode == "Ready" and kickoff == -1:
        raise ValueError("Ready needs the authoritative kickoff owner")
    if mode not in ("Ready", "KickOff_Left", "KickOff_Right") and kickoff != -1:
        raise ValueError("Kickoff owner supplied outside a kickoff")
    penalty = one("Pen")
    penalized = bool(integer(field(penalty, "p")[0], 0, 1))
    seconds = _finite(field(penalty, "s")[0], "penalty time")
    if not penalized and seconds != 0:
        raise ValueError("Unpenalized player has a nonzero sit-out time")
    return ModelOnlyState(
        stamp, play_time, mode, teams, scores, stopped, None if kickoff == -1 else kickoff, penalized, seconds
    )
