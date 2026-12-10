"""Use native packets, including the real paired server serializer when present."""

from types import SimpleNamespace

import pytest
from bitbots_macao_match.model_only_state import MODES, decode_model_only_state


def packet(mode="PlayOn", ko=-1, penalty="(Pen (p 0)(s 0.00))", extra=""):
    return f"(time (now 12.345))(GS (t 5.25)(pm {mode})(tl Ours)(tr Rival)(sl 2)(sr 1)(st 0)(ko {ko}){extra}){penalty}"


@pytest.mark.parametrize("mode", MODES)
def test_all_native_modes(mode):
    ko = 0 if mode in ("Ready", "KickOff_Left") else 1 if mode == "KickOff_Right" else -1
    state = decode_model_only_state(packet(mode, ko))
    assert state.play_mode == mode
    assert (state.main_state, state.set_play) == MODES[mode][:2]
    assert state.restart_side == (ko if mode == "Ready" else MODES[mode][2])
    assert state.stopped == (state.main_state in (0, 2, 4))
    assert state.teams == ("Ours", "Rival") and state.scores == (2, 1)
    assert state.stamp == 12.345 and state.play_time == 5.25


def test_penalty_is_local_and_fractional_not_a_fabricated_reason():
    state = decode_model_only_state(packet(penalty="(Pen (p 1)(s 3.75))"))
    assert state.penalized and state.penalty_seconds == 3.75
    assert not hasattr(state, "penalty_reason")
    assert not hasattr(state, "message_budget")


def test_wait_for_opponent_does_not_invent_a_team():
    state = decode_model_only_state(packet("Initial").replace("(tr Rival)", ""))
    assert state.teams == ("Ours", None)


def test_set_play_stop_is_distinct_from_penalty():
    state = decode_model_only_state(packet("KickIn_Left").replace("(st 0)", "(st 1)"))
    assert state.stopped and not state.penalized and state.restart_side == 0


@pytest.mark.parametrize(
    "text",
    [
        packet("FutureMode"),
        packet("Ready"),
        packet("KickOff_Left", 1),
        packet("PlayOn", 0),
        packet(penalty=""),
        packet(penalty="(Pen (p 0)(s 2))"),
        packet(penalty="(Pen (p 1)(s nan))"),
        packet().replace("(t 5.25)", "(t -1)"),
        packet().replace("12.345", "nan"),
        packet().replace("(st 0)", "(st 2)"),
        packet(extra="(ko -1)"),
        packet().replace("Rival", "Ours"),
        packet() + packet(),
    ],
)
def test_malformed_or_ambiguous_input_is_rejected(text):
    with pytest.raises(ValueError):
        decode_model_only_state(text)


def test_absent_gs_is_not_playing():
    assert decode_model_only_state("(time (now 1))(See)") is None


@pytest.mark.parametrize(
    "own_team,own_id,rival_id,expected_score",
    [
        ("Ours", 6, 7, 2),
        ("Rival", 7, 6, 1),
    ],
)
def test_behavior_projection_resolves_teams_by_wire_names(own_team, own_id, rival_id, expected_score):
    identity = SimpleNamespace(
        team=own_team, opponent="Rival" if own_team == "Ours" else "Ours", team_id=own_id, opponent_id=rival_id
    )
    state = decode_model_only_state(packet("KickOff_Left", 0))
    fields = state.behavior_fields(identity)
    assert fields["own_score"] == expected_score
    assert fields["kicking_team"] == 6
    assert "seconds_remaining" not in fields and "message_budget" not in fields and "game_phase" not in fields
    assert not fields["penalized_in_place"]
    released = decode_model_only_state(packet()).behavior_fields(identity)
    assert released["kicking_team"] == 255


def test_missing_opponent_keeps_behavior_stopped_instead_of_guessing_its_side():
    identity = SimpleNamespace(team="Ours", opponent="Rival", team_id=6, opponent_id=7)
    state = decode_model_only_state(packet("Initial").replace("(tr Rival)", ""))
    with pytest.raises(ValueError, match="Waiting for configured"):
        state.behavior_fields(identity)


def test_real_baseline_serializers_and_enum():
    perceptions = pytest.importorskip("rcsssmj.games.soccer.sim.soccer_perceptions")
    modes = pytest.importorskip("rcsssmj.games.soccer.play_mode")
    assert set(MODES) == {mode.value for mode in modes.PlayMode}
    for mode in modes.PlayMode:
        ko = 0 if mode.value in ("Ready", "KickOff_Left") else 1 if mode.value == "KickOff_Right" else -1
        game = perceptions.GameStatePerception(1.25, mode.value, "Ours", "Rival", 2, 1, False, ko)
        penalty = perceptions.PenaltyPerception(True, 3.75)
        state = decode_model_only_state("(time (now 4.125))" + game.to_sexp() + penalty.to_sexp())
        assert state.play_mode == mode.value and state.penalized and state.penalty_seconds == 3.75
