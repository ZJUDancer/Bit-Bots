"""Start existing match launches in separate ROS domains, with one owner per player."""

import argparse
import os
import signal
import subprocess
import time
from dataclasses import replace
from ipaddress import IPv4Address
from pathlib import Path

import yaml
from bitbots_team_communication.network import local_team_ports

from bitbots_macao_match.game_state import Identity, integer
from bitbots_macao_match.team_network import team_communication_parameters


def read_match_config(source):
    if isinstance(source, Path):
        with source.open(encoding="utf-8") as stream:
            return yaml.safe_load(stream)
    return source


def load_robots(path):
    with path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict) or not isinstance(config.get("robots"), list) or not config["robots"]:
        raise ValueError("Team configuration needs a nonempty robots list")
    robots, domains, players, rosters = [], set(), set(), {}
    for item in config["robots"]:
        domain = integer(item["domain"], 0, 232)
        source = item["match_config"]
        if isinstance(source, str):
            source = (path.parent / source).resolve()
        match = read_match_config(source)
        if not isinstance(match, dict) or not isinstance(match.get("identity"), dict):
            raise ValueError("Each robot needs a match_config file or an inline mapping with identity")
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
    if len(rosters) > 2:
        raise ValueError("RCSSServerMJ supports two opposing teams in one match")
    for name, identity in rosters.items():
        actual = sorted(player for team, player in players if team == name)
        if actual != list(range(1, identity.players_per_team + 1)):
            raise ValueError(f"The configured {name} roster is incomplete")
        opponent = rosters.get(identity.opponent)
        if opponent is not None and (opponent.opponent, opponent.team_id, opponent.opponent_id) != (
            identity.team,
            identity.opponent_id,
            identity.team_id,
        ):
            raise ValueError("The two teams do not agree on names and IDs")
    return robots


def validate_team_networks(robots):
    loopback_channels = {}
    goalkeepers = {}
    occupied = set()
    for _, source, identity in robots:
        config = read_match_config(source)
        network = team_communication_parameters(config, identity)
        if identity.players_per_team > 1:
            goalkeeper = integer(config.get("goalkeeper", 1), 1, identity.players_per_team)
            if goalkeeper != goalkeepers.setdefault(identity.team, goalkeeper):
                raise ValueError(f"Teammates in {identity.team} must agree on the goalkeeper jersey")
        if IPv4Address(network["target_ip"]).is_loopback:
            ports = local_team_ports(network["local_target_ports"], identity.team_id)
            if ports != loopback_channels.setdefault(identity.team, ports):
                raise ValueError(f"Teammates in {identity.team} must use the same ordered UDP port list")
            port = ports[identity.player - 1]
        else:
            port = network["receive_port"]
        if port in occupied:
            raise ValueError(f"Multiple local robots would bind team UDP port {port}")
        occupied.add(port)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("team_config", type=Path)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=60000)
    parser.add_argument("--logs", type=Path, required=True)
    parser.add_argument("--teamcom", action="store_true")
    parser.add_argument("--vision-mode", choices=("symbolic", "rgbd"), default="symbolic")
    parser.add_argument("--server-protocol", choices=("legacy", "model-only"), default="legacy")
    parser.add_argument(
        "--startup-socket-timeout",
        type=float,
        default=75.0,
        help="Seconds to wait for initial scene assembly (default: %(default)s)",
    )
    parser.add_argument(
        "--socket-timeout",
        type=float,
        default=30.0,
        help="Seconds between server packets, including scene rebuilds (default: %(default)s)",
    )
    parser.add_argument(
        "--startup-hold-timeout",
        type=float,
        default=75.0,
        help="Seconds to wait for the first joint command (default: %(default)s)",
    )
    options = parser.parse_args(args)
    if options.server_protocol == "model-only" and options.vision_mode == "rgbd":
        parser.error("Model-only supports symbolic vision, not RGB-D")
    robots = load_robots(options.team_config.resolve())
    if options.teamcom:
        validate_team_networks(robots)
    processes, files = [], []
    options.logs.mkdir(parents=True, exist_ok=True)
    try:
        # Validate every domain before starting any controller. A shared Zenoh
        # router must already be running; each robot owns its domain's /clock.
        for domain, _, _ in robots:
            environment = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
            environment.setdefault("PYTHONPYCACHEPREFIX", str(options.logs.resolve() / ".python-cache"))
            subprocess.run(
                ["ros2", "run", "bitbots_macao_match", "check_domain"], env=environment, check=True, timeout=25
            )
        for domain, source, identity in robots:
            environment = {**os.environ, "ROS_DOMAIN_ID": str(domain)}
            environment.setdefault("PYTHONPYCACHEPREFIX", str(options.logs.resolve() / ".python-cache"))
            log = (options.logs / f"{identity.team}-{identity.player}-domain-{domain}.log").open("w")
            files.append(log)
            if isinstance(source, dict):
                generated = options.logs.resolve() / "match-configs"
                generated.mkdir(exist_ok=True)
                match = generated / f"{identity.team}-{identity.player}.yaml"
                match.write_text(yaml.safe_dump(source, sort_keys=False), encoding="utf-8")
                source = match
            command = [
                "ros2",
                "launch",
                "bitbots_macao_match",
                "macao_match.launch.py",
                f"match_config:={source}",
                f"host:={options.host}",
                f"port:={options.port}",
                f"vision_mode:={options.vision_mode}",
                "localization:=true",
                "path_planning:=true",
                f"server_protocol:={options.server_protocol}",
                "behavior:=true",
                "kick:=true",
                f"teamcom:={str(options.teamcom).lower()}",
                f"startup_socket_timeout:={options.startup_socket_timeout}",
                f"socket_timeout:={options.socket_timeout}",
                f"startup_hold_timeout:={options.startup_hold_timeout}",
            ]
            if options.vision_mode == "symbolic":
                command.append("publish_sparse_line_cloud:=true")
            process = subprocess.Popen(
                command, env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
            )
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
