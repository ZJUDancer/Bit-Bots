"""Translate the server's GS contract without ROS or transport ownership."""

import math
import re
from dataclasses import dataclass

from bitbots_macao_vision.protocol import parse

STATES = {"initial": 0, "ready": 1, "set": 2, "playing": 3, "finished": 4}
PHASES = {
    "first_half": (0, True),
    "second_half": (0, False),
    "first_extra_half": (2, True),
    "second_extra_half": (2, False),
    "penalty_shootout": (1, False),
}
SET_PLAYS = {
    "none": 0, "kick_off": 0, "direct_free_kick": 1, "indirect_free_kick": 2,
    "penalty_kick": 3, "throw_in": 4, "goal_kick": 5, "corner_kick": 6,
}
PENALTIES = {
    "none": 0, "illegal_positioning": 1, "motion_in_set": 2, "motion_in_stop": 3,
    "local_game_stuck": 4, "incapable_robot": 5, "pick_up": 6, "ball_holding": 7,
    "leaving_the_field": 8, "playing_with_arms_hands": 9, "pushing": 10,
    "cautioned": 11, "sent_off": 12, "substitute": 13,
}
MODEL_ONLY_STATES = {
    "Initial": "initial",
    "BeforeKickOff": "initial",
    "Ready": "ready",
    "PlayOn": "playing",
    "Goal_Left": "set",
    "Goal_Right": "set",
    "GameOver": "finished",
}
MODEL_ONLY_RESTARTS = {
    "KickOff": "kick_off",
    "KickIn": "throw_in",
    "corner_kick": "corner_kick",
    "goal_kick": "goal_kick",
    "direct_free_kick": "direct_free_kick",
    "indirect_free_kick": "indirect_free_kick",
    "offside": "indirect_free_kick",
    "penalty_kick": "penalty_kick",
    "penalty_shoot": "penalty_kick",
}


@dataclass(frozen=True)
class Identity:
    team: str
    opponent: str
    team_id: int
    opponent_id: int
    player: int
    players_per_team: int
    competition_type: int
    own_player_color: int
    own_goalie_color: int
    rival_player_color: int
    rival_goalie_color: int

    def __post_init__(self):
        if any(not isinstance(name, str) or re.fullmatch(r"[A-Za-z0-9_-]+", name) is None
               for name in (self.team, self.opponent)) or self.team == self.opponent:
            raise ValueError("Configure distinct server team names")
        for name in ("team_id", "opponent_id"):
            integer(getattr(self, name), 1, 254)
        if self.team_id == self.opponent_id:
            raise ValueError("Team IDs must differ")
        integer(self.player, 1, 99)
        integer(self.players_per_team, 1, 99)
        if self.player > self.players_per_team:
            raise ValueError("Player is outside the configured roster")
        integer(self.competition_type, 0, 2)
        for name in ("own_player_color", "own_goalie_color", "rival_player_color", "rival_goalie_color"):
            integer(getattr(self, name), 0, 9)


def integer(value, low, high):
    if isinstance(value, bool):
        raise ValueError("Boolean is not an integer field")
    number = int(value)
    if str(number) != str(value) or not low <= number <= high:
        raise ValueError(f"Expected integer in [{low}, {high}], got {value!r}")
    return number


def children(node, tag):
    return [item for item in node[1:] if isinstance(item, list) and item and item[0] == tag]


def field(node, tag, count=1, optional=False):
    matches = children(node, tag)
    if not matches and optional:
        return None
    if len(matches) != 1 or len(matches[0]) != count + 1:
        raise ValueError(f"{node[0]}.{tag}: expected one field with {count} value(s)")
    values = matches[0][1:]
    if not all(isinstance(item, str) for item in values):
        raise ValueError(f"{tag}: expected atomic values")
    return values


def enum(node, tag, mapping, optional_default=None):
    value = field(node, tag, optional=optional_default is not None)
    key = optional_default if value is None else value[0]
    if key not in mapping:
        raise ValueError(f"Unsupported {tag}: {key!r}")
    return mapping[key]


def player_info(node):
    player = integer(field(node, "id")[0], 1, 99)
    penalty_field = field(node, "p", 2, optional=True)
    penalty, seconds = 0, 0  # Omission explicitly means no penalty in the server contract.
    if penalty_field is not None:
        if penalty_field[0] not in PENALTIES:
            raise ValueError(f"Unsupported penalty: {penalty_field[0]}")
        penalty = PENALTIES[penalty_field[0]]
        seconds = integer(penalty_field[1], 0, 255)
    cautions = field(node, "c", optional=True)
    return player, {
        "penalty": penalty,
        "seconds_till_unpenalized": seconds,
        "cautions": 0 if cautions is None else integer(cautions[0], 0, 255),
        "penalized": penalty != 0,
        "penalized_in_place": penalty == 2,
        "has_red_card": penalty == 12,
        "has_yellow_card": cautions is not None and integer(cautions[0], 0, 255) == 1,
    }


def team_info(node):
    players = {}
    for item in children(node, "RI"):
        player, data = player_info(item)
        if player in players:
            raise ValueError(f"Duplicate player {player}")
        players[player] = data
    shots = field(node, "ps", 2, optional=True)
    return {
        "name": field(node, "n")[0],
        "goalkeeper": integer(field(node, "gk")[0], 1, 99),
        "score": integer(field(node, "s")[0], 0, 255),
        "message_budget": integer(field(node, "mb")[0], 0, 65535),
        "penalty_shot": 0 if shots is None else integer(shots[0], 0, 255),
        "single_shots": 0 if shots is None else integer(shots[1], 0, 65535),
        "players": players,
    }


def model_only_game_state(game, penalties, identity):
    """Use the compact GS/Pen contract, which reports penalties for this agent only."""
    mode = field(game, "pm")[0]
    restart, _, side = mode.rpartition("_")
    kick = integer(field(game, "ko")[0], -1, 1)
    if mode in MODEL_ONLY_STATES:
        main_state = STATES[MODEL_ONLY_STATES[mode]]
        set_play = SET_PLAYS["none"]
    elif restart in MODEL_ONLY_RESTARTS and side in ("Left", "Right", "left", "right"):
        main_state = STATES["playing"]
        set_play = SET_PLAYS[MODEL_ONLY_RESTARTS[restart]]
        restart_side = int(side.lower() == "right")
        if kick != -1 and kick != restart_side:
            raise ValueError("GS.ko disagrees with the play mode")
        kick = restart_side
    else:
        raise ValueError(f"Unsupported GS.pm: {mode!r}")

    teams = [field(game, tag, optional=True) for tag in ("tl", "tr")]
    names = [team[0] if team else None for team in teams]
    present = [name for name in names if name is not None]
    ids = {identity.team: identity.team_id, identity.opponent: identity.opponent_id}
    if identity.team not in present or len(present) != len(set(present)) or set(present) - ids.keys():
        raise ValueError("GS team names do not match configured own/opponent names")
    own_side = names.index(identity.team)
    scores = [integer(field(game, tag)[0], 0, 255) for tag in ("sl", "sr")]
    play_time = float(field(game, "t")[0])
    if not math.isfinite(play_time) or play_time < 0:
        raise ValueError("Invalid GS play time")
    stopped = bool(integer(field(game, "st")[0], 0, 1))

    if len(penalties) != 1:
        raise ValueError("Model-only perception needs one Pen for this agent")
    penalty_message = penalties[0]
    penalized = bool(integer(field(penalty_message, "p")[0], 0, 1))
    seconds = float(field(penalty_message, "s")[0])
    if not math.isfinite(seconds) or not 0 <= seconds <= 255 or (not penalized and seconds != 0):
        raise ValueError("Invalid Pen duration")
    result = {
        "players_per_team": identity.players_per_team,
        "main_state": main_state,
        "set_play": set_play,
        "stopped": stopped or mode in ("Goal_Left", "Goal_Right"),
        "kicking_team": 255 if kick == -1 else ids.get(names[kick], 255),
        "own_score": scores[own_side],
        "rival_score": scores[1 - own_side],
        "penalized": penalized,
        "penalized_in_place": False,  # Pen describes the server's sideline sit-out.
        "seconds_till_unpenalized": math.ceil(seconds),
    }
    if restart == "penalty_shoot":
        result["game_phase"] = PHASES["penalty_shootout"][0]
    # No phase/timer (except explicit shoot-out), penalty reason or teammate status on this wire.
    return result


def legacy_game_state(game, identity, expected_goalkeeper):
    teams = [team_info(node) for node in children(game, "TI")]
    by_name = {team["name"]: team for team in teams}
    if len(teams) != 2 or len(by_name) != 2 or set(by_name) != {identity.team, identity.opponent}:
        raise ValueError("GS team names do not match configured own/opponent names")
    own, rival = by_name[identity.team], by_name[identity.opponent]
    if expected_goalkeeper and own["goalkeeper"] != expected_goalkeeper:
        raise ValueError(f"Server goalkeeper is #{own['goalkeeper']}; the configured goalkeeper is #{expected_goalkeeper}")
    if sorted(own["players"]) != list(range(1, identity.players_per_team + 1)):
        raise ValueError("Own RI roster is incomplete; missing players are not unpenalized defaults")
    phase, first_half = enum(game, "gp", PHASES)
    kick = field(game, "kt", optional=True)
    ids = {identity.team: identity.team_id, identity.opponent: identity.opponent_id}
    if kick is not None and kick[0] not in ids:
        raise ValueError("Unknown kicking team")
    secondary = field(game, "st", optional=True)
    field(game, "stop", count=0, optional=True)
    result = {
        "players_per_team": len(own["players"]),
        "game_phase": phase,
        "main_state": enum(game, "s", STATES),
        "set_play": enum(game, "sp", SET_PLAYS, optional_default="none"),
        "first_half": first_half,
        "stopped": bool(children(game, "stop")),
        "kicking_team": 255 if kick is None else ids[kick[0]],
        "own_score": own["score"], "rival_score": rival["score"],
        "seconds_remaining": integer(field(game, "rt")[0], -32768, 32767),
        "secondary_time": 0 if secondary is None else integer(secondary[0], -32768, 32767),
        "penalty_shot": own["penalty_shot"], "single_shots": own["single_shots"],
        "message_budget": own["message_budget"],
        **own["players"][identity.player],
    }
    for suffix, key in (("penalty", "penalized"), ("yellow_card", "has_yellow_card"), ("red_card", "has_red_card")):
        result[f"team_mates_with_{suffix}"] = [own["players"][player][key] for player in sorted(own["players"])]
    return result


def convert_game_state(text, identity, expected_goalkeeper=0):
    """Return (simulation timestamp, ROS field dictionary), or None when GS is absent."""
    roots = parse(text)
    games = [node for node in roots if node and node[0] == "GS"]
    if not games:
        return None
    if len(games) != 1:
        raise ValueError("Expected one GS per perception")
    times = [node for node in roots if node and node[0] == "time"]
    if len(times) != 1:
        raise ValueError("GS needs one simulation timestamp")
    stamp = float(field(times[0], "now")[0])
    if not math.isfinite(stamp) or not 0 <= stamp < 2**31:
        raise ValueError("Invalid simulation timestamp")
    game = games[0]
    if children(game, "pm"):
        if children(game, "s") or children(game, "TI"):
            raise ValueError("GS mixes legacy and model-only fields")
        penalties = [node for node in roots if node and node[0] == "Pen"]
        result = model_only_game_state(game, penalties, identity)
    else:
        result = legacy_game_state(game, identity, expected_goalkeeper)
    for name in ("competition_type", "own_player_color", "own_goalie_color", "rival_player_color", "rival_goalie_color"):
        result[name] = getattr(identity, name)
    return stamp, result
