"""Start the paired simulator and the local PiPlus match roster."""

import argparse
import os
import re
import shutil
import signal
import socket
import subprocess
import time
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from bitbots_macao_match.team import load_robots

MATCH_FIELDS = {3: ("HSL Small", "hsl_s_26", "mf_26"), 5: ("HSL Middle", "hsl_m_26", "ma_26")}
AGENT_ACTIVE = re.compile(r"Agent (\S+) #(\d+) @ .* activated\.")
VIEWER_REMOVED = "[INFO] Monitor <rcsssmj.monitor.mujoco_monitor.MujocoMonitor object"


def local_ports():
    with socket.socket() as agent, socket.socket() as monitor:
        agent.bind(("127.0.0.1", 0))
        monitor.bind(("127.0.0.1", 0))
        return agent.getsockname()[1], monitor.getsockname()[1]


def stop_group(process, timeout):
    if process is None:
        return
    for sig, grace in ((signal.SIGINT, timeout), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + grace
        # The ros2 wrapper can exit before run_team has closed its launch groups.
        while time.monotonic() < deadline:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.1)
    process.poll()


def resolve_server(explicit):
    if explicit is not None:
        candidate = explicit.expanduser().resolve()
        if not candidate.is_file() or not os.access(candidate, os.X_OK):
            raise ValueError(f"Server executable is missing or not executable: {candidate}")
        return str(candidate)
    sibling = Path("../dancer-rcssservermj/.venv/bin/rcssservermj").resolve()
    if sibling.is_file() and os.access(sibling, os.X_OK):
        return str(sibling)
    installed = shutil.which("rcssservermj")
    if installed:
        return installed
    raise ValueError("Install the paired server beside Bit-Bots, or pass --server /path/to/rcssservermj.")


def launch_match(options, server_executable, roster, teams, expected_players, log_dir):
    agent_port, monitor_port = local_ports()
    _, field, rules = MATCH_FIELDS[options.players]
    environment = {
        **os.environ,
        "OPENBLAS_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
        "MKL_NUM_THREADS": "1",
        "MALLOC_ARENA_MAX": "2",
    }
    server_env = {**environment, "RCSSSMJ_SIMPLE_VIEW": "0" if options.detailed_view else "1"}
    # Let the server's own interpreter load its dependencies, independently of the ROS overlay.
    server_env.pop("PYTHONPATH", None)
    server_env.pop("PYTHONHOME", None)
    if os.environ.get("WSL_DISTRO_NAME") and not options.detailed_view and options.vision_mode == "symbolic":
        # Software OpenGL is the validated default for the light WSLg monitor.
        server_env.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
        server_env.setdefault("GALLIUM_DRIVER", "llvmpipe")
    client_env = {
        **environment,
        "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    }
    server_command = [
        server_executable,
        "--host",
        "127.0.0.1",
        "--aport",
        str(agent_port),
        "--mport",
        str(monitor_port),
        "--field",
        field,
        "--rules",
        "ssim26" if options.server_protocol == "model-only" else rules,
        "--sequential",
        "--sync",
        "--render" if options.render else "--no-render",
    ]
    if options.server_protocol == "model-only":
        server_command.extend(("--level", "foundation" if options.players == 3 else "advanced"))
    else:
        server_command.extend(("--teams", *teams, "--manual-kickoff" if options.render else "--auto-kickoff"))
    if options.vision_mode == "rgbd":
        server_command.append("--rgbd")
        if options.rgbd_resolution:
            server_command.extend(("--rgbd-resolution", options.rgbd_resolution))
    client_command = [
        "ros2",
        "run",
        "bitbots_macao_match",
        "run_team",
        str(roster),
        "--host",
        "127.0.0.1",
        "--port",
        str(agent_port),
        "--server-protocol",
        options.server_protocol,
        "--vision-mode",
        options.vision_mode,
        "--logs",
        str(log_dir),
    ]
    client_command.append("--teamcom")

    server = clients = None
    active_players = set()
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signals = (signal.SIGINT, signal.SIGHUP, signal.SIGTERM)
    old_handlers = {sig: signal.signal(sig, request_stop) for sig in signals}
    try:
        server_log = log_dir / "server.log"
        client_log = log_dir / "clients.log"
        with server_log.open("w", encoding="utf-8") as output:
            server = subprocess.Popen(
                server_command,
                cwd=log_dir,
                env=server_env,
                stdout=output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        deadline = time.monotonic() + 45
        with server_log.open(encoding="utf-8") as output:
            while not stopping:
                for line in output:
                    if line.startswith(VIEWER_REMOVED):
                        stopping = True
                        break
                    if clients is None and "Running a sequential simulation update loop" in line:
                        with client_log.open("w", encoding="utf-8") as client_output:
                            clients = subprocess.Popen(
                                client_command,
                                env=client_env,
                                stdout=client_output,
                                stderr=subprocess.STDOUT,
                                start_new_session=True,
                            )
                        print(f"Server ready. Starting {len(expected_players)} PiPlus clients.", flush=True)
                        deadline = time.monotonic() + options.startup_timeout
                    active = AGENT_ACTIVE.search(line)
                    if active and active.groups() in expected_players:
                        active_players.add(active.groups())
                        if options.server_protocol == "model-only" and active_players == expected_players:
                            deadline = None
                            print(
                                "All native clients connected. Wait for placement, then press K in the viewer "
                                "to enter Ready. Native team communication uses penalty/freshness gating.",
                                flush=True,
                            )
                    if line.startswith("[INFO] Opening POSITIONING:"):
                        print("All players placed and walking to their kickoff positions.", flush=True)
                        deadline = None
                    if line.startswith("[INFO] Opening READY:"):
                        if options.render:
                            print("Both teams are READY. Press K in the MuJoCo window to kick off.", flush=True)
                        else:
                            print("All players placed. READY started.", flush=True)
                        deadline = None
                if stopping:
                    break
                if server.poll() is not None:
                    raise RuntimeError(f"Server exited with status {server.returncode}. See {server_log}")
                if clients is not None and clients.poll() is not None:
                    raise RuntimeError(f"Team runner exited with status {clients.returncode}. See {client_log}")
                if deadline is not None and time.monotonic() >= deadline:
                    raise RuntimeError(
                        f"Timed out waiting for initial placement with {len(active_players)}/{len(expected_players)} clients connected."
                    )
                time.sleep(0.25)
        print("Closing match.", flush=True)
    finally:
        stop_group(clients, 35)
        stop_group(server, 10)
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--players",
        type=int,
        choices=MATCH_FIELDS,
        default=3,
        help="Players per team: 3 on HSL Small or 5 on HSL Middle",
    )
    parser.add_argument("--server", type=Path, help="Executable from the paired server checkout")
    parser.add_argument("--vision-mode", choices=("symbolic", "rgbd"), default="symbolic")
    parser.add_argument(
        "--server-protocol",
        choices=("legacy", "model-only"),
        default="legacy",
        help="Select the paired server CLI and game-state contract explicitly",
    )
    parser.add_argument("--rgbd-resolution", help="Optional camera size such as 320x180, for RGB-D only")
    parser.add_argument("--render", action=argparse.BooleanOptionalAction, default=True, help="Show the MuJoCo viewer")
    parser.add_argument(
        "--detailed-view", action="store_true", help="Use the larger viewer with shadows and reflections"
    )
    parser.add_argument("--logs", type=Path, default=Path("log/macao"), help="Directory for timestamped run logs")
    parser.add_argument("--startup-timeout", type=int, default=180, help="Seconds to wait for both teams to place")
    options = parser.parse_args(args)
    if options.server_protocol == "model-only" and options.vision_mode == "rgbd":
        parser.error("The model-only server does not expose an RGB-D pipeline")
    if options.server_protocol == "model-only" and not options.render:
        parser.error(
            "Model-only local matches currently require viewer K for kickoff; no automatic kickoff is fabricated"
        )
    if options.startup_timeout <= 0:
        parser.error("--startup-timeout must be positive")
    if options.rgbd_resolution and options.vision_mode != "rgbd":
        parser.error("--rgbd-resolution requires --vision-mode rgbd")
    if options.render and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("The MuJoCo viewer needs a Linux display or WSLg. Use --no-render on a headless machine.")
    try:
        server = resolve_server(options.server)
        get_package_share_directory("rmw_cyclonedds_cpp")
        share = Path(get_package_share_directory("bitbots_macao_match"))
        roster = share / "config" / f"macao_{options.players}v{options.players}.yaml"
        robots = load_robots(roster)
        teams = tuple(dict.fromkeys(identity.team for _, _, identity in robots))
        players = {(identity.team, str(identity.player)) for _, _, identity in robots}
    except (OSError, ValueError, PackageNotFoundError) as error:
        parser.error(str(error))
    log_dir = options.logs.expanduser().resolve() / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    try:
        log_dir.mkdir(parents=True)
        field_name, _, _ = MATCH_FIELDS[options.players]
        print(f"{field_name} {options.players}v{options.players} ({options.vision_mode}). Logs: {log_dir}", flush=True)
        launch_match(options, server, roster, teams, players, log_dir)
    except (OSError, RuntimeError) as error:
        parser.exit(1, f"{error}\nMatch logs: {log_dir}\n")
    return 0
