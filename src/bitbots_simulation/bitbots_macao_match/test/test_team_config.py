"""Prevent duplicate controllers, incomplete rosters and contradictory team IDs."""

from dataclasses import asdict
from pathlib import Path

import pytest
import yaml
from bitbots_macao_match.game_state import Identity
from bitbots_macao_match.team import load_robots, validate_team_networks
from bitbots_macao_match.team_network import team_communication_parameters


def write_fixture(tmp_path, duplicate_domain=False, roster=1, wrong_opponent_id=False):
    own = Identity("Ours", "Rival", 6, 7, 1, roster, 1, 0, 0, 1, 1)
    rival = Identity("Rival", "Ours", 7, 8 if wrong_opponent_id else 6, 1, 1, 1, 1, 1, 0, 0)
    for name, identity in (("own.yaml", own), ("rival.yaml", rival)):
        (tmp_path / name).write_text(yaml.safe_dump({"identity": asdict(identity)}))
    path = tmp_path / "team.yaml"
    path.write_text(
        yaml.safe_dump(
            {
                "robots": [
                    {"domain": 71, "match_config": "own.yaml"},
                    {"domain": 71 if duplicate_domain else 72, "match_config": "rival.yaml"},
                ]
            }
        )
    )
    return path


def test_two_teams_use_separate_domains_and_resolved_config_paths(tmp_path):
    robots = load_robots(write_fixture(tmp_path))
    assert [domain for domain, _, _ in robots] == [71, 72]
    assert all(path.is_absolute() for _, path, _ in robots)


@pytest.mark.parametrize(
    "options",
    [
        {"duplicate_domain": True},
        {"roster": 2},
        {"wrong_opponent_id": True},
    ],
)
def test_unsafe_team_compositions_are_rejected(tmp_path, options):
    with pytest.raises(ValueError):
        load_robots(write_fixture(tmp_path, **options))


@pytest.mark.parametrize("size", [3, 5])
def test_builtin_roster_has_unique_domains_players_and_udp_channels(size):
    config = Path(__file__).resolve().parents[1] / "config" / f"macao_{size}v{size}.yaml"
    robots = load_robots(config)
    assert len(robots) == 2 * size
    validate_team_networks(robots)
    for _, source, identity in robots:
        assert identity.players_per_team == size
        # GameState.msg defines Small and Middle as separate division IDs.
        assert identity.competition_type == (0 if size == 3 else 1)
        assert (source["role"] == "goalie") == (identity.player == 1)
        network = team_communication_parameters(source, identity)
        assert network["target_ip"] == "127.0.0.1"
        assert len(network["local_target_ports"]) == size


def test_explicit_udp_ports_are_validated_after_the_team_offset(tmp_path):
    robots = load_robots(write_fixture(tmp_path))
    _, _, identity = robots[0]
    with pytest.raises(ValueError, match="after the team ID offset"):
        team_communication_parameters(
            {"team_communication": {"target_ip": "127.0.0.1", "local_target_ports": [65535]}}, identity
        )


def test_port_overlap_between_teams_is_rejected(tmp_path):
    left, right = load_robots(write_fixture(tmp_path))
    left_identity, right_identity = left[2], right[2]
    left_config = {"team_communication": {"target_ip": "127.0.0.1", "local_target_ports": [4011]}}
    right_config = {"team_communication": {"target_ip": "127.0.0.1", "local_target_ports": [4001]}}
    with pytest.raises(ValueError, match="Multiple local robots"):
        validate_team_networks([(left[0], left_config, left_identity), (right[0], right_config, right_identity)])
