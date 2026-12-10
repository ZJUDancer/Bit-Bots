"""Exercise match transitions and reject ambiguous state rather than enabling play."""

from dataclasses import replace

import pytest
from bitbots_macao_match.game_state import Identity, convert_game_state

IDENTITY = Identity("Ours", "Rival", 6, 7, 1, 2, 0, 0, 0, 1, 1)


def packet(state="playing", extra="", phase="first_half", own="", rival=""):
    return (
        f"(time (now 12.34))(GS (gp {phase})(s {state})(kt Ours)(rt 450){extra}"
        f"(TI (n Ours)(gk 1)(s 2)(mb 100)(RI (id 1){own})(RI (id 2)))"
        f"(TI (n Rival)(gk 1)(s 1)(mb 90){rival}))"
    )


@pytest.mark.parametrize("state,number", [("initial", 0), ("ready", 1), ("set", 2), ("playing", 3), ("finished", 4)])
def test_main_state_transitions(state, number):
    stamp, data = convert_game_state(packet(state), IDENTITY)
    assert stamp == 12.34
    assert data["main_state"] == number
    assert data["kicking_team"] == 6
    assert data["own_score"] == 2 and data["rival_score"] == 1
    assert data["players_per_team"] == 2


def test_absent_flags_are_contract_defaults_not_missing_measurements():
    _, data = convert_game_state(packet(), IDENTITY)
    assert not data["stopped"] and not data["penalized"]
    assert data["secondary_time"] == 0
    assert data["set_play"] == 0
    assert data["team_mates_with_penalty"] == [False, False]


def test_stop_secondary_clock_and_penalty_are_independent():
    _, data = convert_game_state(packet(extra="(stop)(st 15)", own="(p motion_in_set 8)(c 1)"), IDENTITY)
    assert data["stopped"]
    assert data["secondary_time"] == 15
    assert data["penalized_in_place"] and data["seconds_till_unpenalized"] == 8
    assert data["team_mates_with_yellow_card"] == [True, False]
    assert not data["has_red_card"]


@pytest.mark.parametrize("phase,expected,first", [
    ("first_half", 0, True), ("second_half", 0, False),
    ("first_extra_half", 2, True), ("second_extra_half", 2, False), ("penalty_shootout", 1, False),
])
def test_phase_and_half_mapping(phase, expected, first):
    _, data = convert_game_state(packet(phase=phase), IDENTITY)
    assert (data["game_phase"], data["first_half"]) == (expected, first)


@pytest.mark.parametrize("name,code", [
    ("direct_free_kick", 1), ("indirect_free_kick", 2), ("penalty_kick", 3),
    ("throw_in", 4), ("goal_kick", 5), ("corner_kick", 6), ("kick_off", 0),
])
def test_set_plays(name, code):
    assert convert_game_state(packet(extra=f"(sp {name})"), IDENTITY)[1]["set_play"] == code


def test_no_owner_and_opponent_owner():
    assert convert_game_state(packet().replace("(kt Ours)", ""), IDENTITY)[1]["kicking_team"] == 255
    assert convert_game_state(packet().replace("(kt Ours)", "(kt Rival)"), IDENTITY)[1]["kicking_team"] == 7


def test_sent_off_and_removed_penalty_are_not_in_place():
    _, data = convert_game_state(packet(own="(p sent_off 255)(c 2)"), IDENTITY)
    assert data["has_red_card"] and data["penalized"] and not data["penalized_in_place"]
    assert data["team_mates_with_red_card"] == [True, False]
    assert not convert_game_state(packet(own="(p motion_in_stop 5)"), IDENTITY)[1]["penalized_in_place"]


@pytest.mark.parametrize("text", [
    packet(state="future_state"), packet(phase="future_half"), packet(extra="(sp magic)"),
    packet().replace("(kt Ours)", "(kt Unknown)"), packet().replace("(n Ours)", "(n Other)"),
    packet().replace("(RI (id 2))", ""), packet().replace("(RI (id 2))", "(RI (id 1))"),
    packet().replace("(time (now 12.34))", ""), packet().replace("12.34", "nan"),
    packet(extra="(st 1)(st 2)"), packet(extra="(stop 1)"), packet(own="(p future_penalty 1)"),
    packet().replace("(s 2)", "(s 999)"), packet().replace("(rt 450)", "(rt 1.5)"),
    packet() + packet(),
])
def test_unsafe_or_ambiguous_input_is_rejected(text):
    with pytest.raises((ValueError, TypeError)):
        convert_game_state(text, IDENTITY)


def test_no_gs_is_not_a_default_playing_state():
    assert convert_game_state("(time (now 12))(See)", IDENTITY) is None


def test_opponent_can_have_partial_or_empty_roster():
    assert convert_game_state(packet(rival="(RI (id 3))"), IDENTITY)[1]["rival_score"] == 1


def test_server_goalkeeper_must_match_the_formation_configuration():
    assert convert_game_state(packet(), IDENTITY, expected_goalkeeper=1)
    with pytest.raises(ValueError, match="Server goalkeeper is #1"):
        convert_game_state(packet(), IDENTITY, expected_goalkeeper=2)


@pytest.mark.parametrize("changes", [
    {"team": "Rival"}, {"team_id": 7}, {"player": 3}, {"competition_type": -1},
    {"own_player_color": -1}, {"team_id": True}, {"players_per_team": 0},
    {"team": "../outside"}, {"opponent": "two words"},
])
def test_invalid_identity(changes):
    with pytest.raises(ValueError):
        replace(IDENTITY, **changes)


def test_against_actual_server_serializer():
    # Optional integration check: the server source must be on PYTHONPATH.
    perceptions = pytest.importorskip("rcsssmj.games.soccer.sim.soccer_perceptions")
    if not hasattr(perceptions, "TeamInfo"):
        gs = perceptions.GameStatePerception(45.0, "direct_free_kick_right", "Ours", "Rival", 2, 1, True)
        penalty = perceptions.PenaltyPerception(True, 4.25)
        _, data = convert_game_state("(time (now 50))" + gs.to_sexp() + penalty.to_sexp(), IDENTITY)
        assert data["penalized"] and data["stopped"]
        assert data["seconds_till_unpenalized"] == 5
        assert data["kicking_team"] == 7 and data["set_play"] == 1
        return
    own = perceptions.TeamInfo("Ours", 1, 2, 0, 0, 100, [
        perceptions.RobotInfo(1, "motion_in_set", 5, 1), perceptions.RobotInfo(2, None, 0, 0),
    ])
    rival = perceptions.TeamInfo("Rival", 1, 1, 0, 0, 90, [])
    gs = perceptions.GameStatePerception(True, "second_half", "set", "penalty_kick", "Rival", 45, 2, own, rival)
    _, data = convert_game_state("(time (now 3))" + gs.to_sexp(), IDENTITY)
    assert data["penalized_in_place"] and data["stopped"]
    assert data["kicking_team"] == 7 and data["set_play"] == 3
