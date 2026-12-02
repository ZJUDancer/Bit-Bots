"""Start existing match launches in separate ROS domains, with one owner per player."""

import argparse
import os
import signal
import subprocess
import time
from dataclasses import replace
from pathlib import Path

import yaml

from bitbots_macao_match.game_state import Identity, integer


def load_robots(path):
    with path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or not isinstance(config.get("robots"), list) or not config["robots"]:
        raise ValueError("Team configuration needs a nonempty robots list")
    robots, domains, players, rosters = [], set(), set(), {}
    for item in config["robots"]:
        domain = integer(item["domain"], 0, 232)
        source = (path.parent / item["match_config"]).resolve()
        with source.open(encoding="utf-8") as stream:
            match = yaml.safe_load(stream)
        identity = Identity(**match["identity"])
        key = (identity.team, identity.player)
        if domain in domains or key in players:
            raise ValueError("Each configured robot needs a unique domain and (team, player) identity")
        domains.add(domain)
        players.add(key)
        previous = rosters.setdefault(identity.team, identity)
        if replace(identity, player=previous.player) != previous:
            raise ValueError(f"Inconsistent team identities for {identity.team}")
        robots.append((domain, source, identity))
    for name, identity in rosters.items():
        actual = sorted(player for team, player in players if team == name)
        if actual != list(range(1, identity.players_per_team + 1)):
            raise ValueError(f"The configured {name} roster is incomplete")
        opponent = rosters.get(identity.opponent)
        if opponent is not None and (opponent.opponent, opponent.team_id, opponent.opponent_id) != (
            identity.team, identity.opponent_id, identity.team_id
        ):
            raise ValueError("The two teams do not agree on names and IDs")
    return robots


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("team_config", type=Path)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=60000)
    parser.add_argument("--logs", type=Path, required=True)
    parser.add_argument("--teamcom", action="store_true")
    options = parser.parse_args(args)
    robots = load_robots(options.team_config.resolve())
    processes, files = [], []
    options.logs.mkdir(parents=True, exist_ok=True)
    try:
        # Validate every domain before starting any controller. A shared Zenoh
        # router must already be running; each robot owns its domain's /clock.
        for domain, _, _ in robots:
            environment = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
            environment.setdefault("PYTHONPYCACHEPREFIX", str(options.logs.resolve() / ".python-cache"))
            subprocess.run(["ros2", "run", "bitbots_macao_match", "check_domain"], env=environment,
                           check=True, timeout=25)
        for domain, source, identity in robots:
            environment = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
            environment.setdefault("PYTHONPYCACHEPREFIX", str(options.logs.resolve() / ".python-cache"))
            log = (options.logs / f"{identity.team}-{identity.player}-domain-{domain}.log").open("w")
            files.append(log)
            command = [
                "ros2", "launch", "bitbots_macao_match", "macao_match.launch.py",
                f"match_config:={source}", f"host:={options.host}", f"port:={options.port}",
                "localization:=true", "publish_sparse_line_cloud:=true", "path_planning:=true",
                "behavior:=true", "kick:=true", f"teamcom:={str(options.teamcom).lower()}",
            ]
            process = subprocess.Popen(command, env=environment, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            processes.append(process)
            print(f"Started {identity.team} #{identity.player} in domain {domain}: {log.name}", flush=True)
        while True:
            for process in processes:
                if process.poll() is not None:
                    raise RuntimeError(f"Match client {process.pid} exited with {process.returncode}; inspect logs")
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        for process in processes:
            if process.poll() is None:
                # ROS launch forwards the signal to its children itself.
                process.send_signal(signal.SIGINT)
        for process in processes:
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        for stream in files:
            stream.close()
