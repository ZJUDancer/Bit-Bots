"""Pair each built-in roster's RGB projection with the canonical ball model."""

import os
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml


@pytest.mark.parametrize("size,ball,division", [(3, 2, 0), (4, 2, 0), (5, 3, 1)])
def test_roster_projection_matches_selected_server_ball(size, ball, division):
    server = os.environ.get("MACAO_SERVER_SOURCE")
    if not server:
        pytest.skip("Set MACAO_SERVER_SOURCE to the canonical server checkout")
    model = Path(server) / f"src/rcsssmj/resources/environments/soccer/ball_{ball}.xml"
    radius = float(ET.parse(model).getroot().find(".//geom[@name='ball']").get("size"))
    config = Path(__file__).resolve().parents[1] / "config" / f"macao_{size}v{size}.yaml"
    roster = yaml.safe_load(config.read_text())
    for robot in roster["robots"]:
        assert robot["match_config"]["identity"]["competition_type"] == division
        assert robot["match_config"]["rgbd_ball_diameter"] == pytest.approx(2 * radius)
