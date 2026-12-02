"""Prevent duplicate controllers, incomplete rosters and contradictory team IDs."""

from dataclasses import asdict

import pytest
import yaml

from bitbots_macao_match.game_state import Identity
from bitbots_macao_match.team import load_robots


def write_fixture(tmp_path, duplicate_domain=False, roster=1, wrong_opponent_id=False):
    own = Identity("Ours", "Rival", 6, 7, 1, roster, 1, 0, 0, 1, 1)
    rival = Identity("Rival", "Ours", 7, 8 if wrong_opponent_id else 6, 1, 1, 1, 1, 1, 0, 0)
    for name, identity in (("own.yaml", own), ("rival.yaml", rival)):
        (tmp_path / name).write_text(yaml.safe_dump({"identity": asdict(identity)}))
    path = tmp_path / "team.yaml"
    path.write_text(yaml.safe_dump({"robots": [
        {"domain": 71, "match_config": "own.yaml"},
        {"domain": 71 if duplicate_domain else 72, "match_config": "rival.yaml"},
    ]}))
    return path


def test_two_teams_use_separate_domains_and_resolved_config_paths(tmp_path):
    robots = load_robots(write_fixture(tmp_path))
    assert [domain for domain, _, _ in robots] == [71, 72]
    assert all(path.is_absolute() for _, path, _ in robots)


@pytest.mark.parametrize("options", [
    {"duplicate_domain": True}, {"roster": 2}, {"wrong_opponent_id": True},
])
def test_unsafe_team_compositions_are_rejected(tmp_path, options):
    with pytest.raises(ValueError):
        load_robots(write_fixture(tmp_path, **options))
