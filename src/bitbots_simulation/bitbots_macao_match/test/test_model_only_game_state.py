from dataclasses import replace
from pathlib import Path

import pytest
from bitbots_macao_match.game_state import Identity, convert_game_state

IDENTITY = Identity("Ours", "Rival", 6, 7, 1, 1, 0, 0, 0, 1, 1)
FIXTURE = Path(__file__).with_name("fixtures") / "model_only_server.sxp"


@pytest.fixture(scope="module")
def samples():
    lines = iter(FIXTURE.read_text().splitlines())
    return {name.removeprefix("# "): packet for name, packet in zip(lines, lines, strict=True)}


@pytest.mark.parametrize(
    "name,state,kicking_team,penalized",
    [
        ("initial_single_team", 0, 255, False),
        ("initial_both_teams", 0, 255, False),
        ("ready", 1, 7, False),
        ("kickoff", 3, 7, False),
        ("penalized", 3, 7, True),
        ("play_on", 3, 255, True),
    ],
)
def test_captured_server_packets(samples, name, state, kicking_team, penalized):
    stamp, data = convert_game_state(samples[name], IDENTITY)
    assert stamp > 0
    assert data["main_state"] == state
    assert data["kicking_team"] == kicking_team
    assert data["penalized"] is penalized
    assert data["penalized_in_place"] is False
    assert (data["seconds_till_unpenalized"] > 0) is penalized
    assert data["players_per_team"] == 1
    assert data["own_score"] == data["rival_score"] == 0
    assert {
        "penalty", "first_half", "seconds_remaining", "message_budget", "team_mates_with_penalty",
    }.isdisjoint(data)


def test_stopped_restart_uses_play_mode_side_and_scores_follow_configured_team(samples):
    packet = (
        samples["play_on"]
        .replace("(pm PlayOn)", "(pm direct_free_kick_right)")
        .replace("(sl 0)(sr 0)(st 0)", "(sl 2)(sr 1)(st 1)")
    )
    right = replace(IDENTITY, team="Rival", opponent="Ours", team_id=7, opponent_id=6)
    _, data = convert_game_state(packet, right)
    assert (data["own_score"], data["rival_score"], data["kicking_team"]) == (1, 2, 7)
    assert data["main_state"] == 3
    assert data["stopped"]
    assert data["set_play"] == 1


@pytest.mark.parametrize(
    "old,new,reason",
    [
        ("(pm Initial)", "(pm Future)", "Unsupported GS.pm"),
        ("(pm Initial)", "(pm Initial)(s playing)", "mixes legacy"),
        ("(tl Ours)", "(tl Another)", "team names"),
        ("(tl Ours)", "(tl Ours)(tr Ours)", "team names"),
        ("(Pen (p 0)(s 0.00))", "", "one Pen"),
        ("(Pen (p 0)(s 0.00))", "(Pen (p 0)(s 0))(Pen (p 0)(s 0))", "one Pen"),
        ("(p 0)(s 0.00)", "(p 1)(s nan)", "Pen duration"),
        ("(p 0)(s 0.00)", "(p 0)(s 1.0)", "Pen duration"),
        ("(ko -1)", "(ko 2)", "Expected integer"),
        ("(st 0)", "(st 2)", "Expected integer"),
        ("(t 0.0)", "(t inf)", "Invalid GS play time"),
    ],
)
def test_invalid_packets_are_rejected(samples, old, new, reason):
    packet = samples["initial_single_team"]
    assert old in packet
    with pytest.raises(ValueError, match=reason):
        convert_game_state(packet.replace(old, new), IDENTITY)
