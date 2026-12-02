"""Configure the native Bit-Bots UDP team channel for a simulated roster."""

from ipaddress import IPv4Address

from bitbots_team_communication.network import local_team_ports

from bitbots_macao_match.game_state import Identity, integer


def team_communication_parameters(config: dict, identity: Identity) -> dict:
    if identity.own_player_color not in (0, 1):
        raise ValueError("Bit-Bots team communication requires a blue (0) or red (1) team color")
    network = dict(target_ip="127.0.0.1") if "team_communication" not in config else config["team_communication"]
    allowed = {"target_ip", "target_port", "receive_port", "local_target_ports"}
    if not isinstance(network, dict) or "target_ip" not in network or set(network) - allowed:
        raise ValueError("Invalid team_communication settings")
    address = IPv4Address(network["target_ip"])
    network = {**network, "target_ip": str(address)}
    for key in ("target_port", "receive_port"):
        if key in network:
            integer(network[key], 1, 65535)
    if address.is_loopback:
        ports = network.get("local_target_ports", list(range(4001, 4001 + identity.players_per_team)))
        if not isinstance(ports, list) or len(ports) != identity.players_per_team:
            raise ValueError("Loopback team communication needs one UDP base port per player")
        ports = [integer(port, 1, 65535) for port in ports]
        if len(set(ports)) != len(ports):
            raise ValueError("Loopback team communication needs distinct UDP base ports")
        local_team_ports(ports, identity.team_id)
        network["local_target_ports"] = ports
    elif not {"target_port", "receive_port"}.issubset(network):
        raise ValueError("Network team communication needs explicit target_port and receive_port")
    return network
