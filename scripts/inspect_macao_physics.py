"""Report compiled MuJoCo options without changing either simulator's physics."""

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco


def options(model):
    names = (
        "timestep", "solver", "integrator", "iterations", "ls_iterations", "cone",
        "impratio", "disableflags", "tolerance", "ls_tolerance", "noslip_iterations",
    )
    return {name: getattr(model.opt, name) for name in names}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server_world", type=Path)
    parser.add_argument("--server-substeps", type=int, required=True,
                        help="Read from the actual server runtime; never infer from policy frequency")
    args = parser.parse_args()
    if args.server_substeps < 1:
        parser.error("server-substeps must be positive")
    source = Path(__file__).resolve().parents[1] / "src/bitbots_simulation/bitbots_mujoco_sim/xml/kid_field.xml"
    option = ET.parse(source).getroot().find("option")
    if option is None:
        raise ValueError(f"No physics option element in {source}")
    # Compile the native option subtree in isolation. The full scene can need
    # generated replicate counts; this is deliberately not a whole-scene contract.
    native = mujoco.MjModel.from_xml_string(
        "<mujoco>" + ET.tostring(option, encoding="unicode") + "<worldbody/></mujoco>"
    )
    server = mujoco.MjModel.from_xml_path(str(args.server_world.resolve()))
    print(json.dumps({
        "native_option_source": str(source),
        "native_option_subtree_only": options(native),
        "server_compiled_world": options(server),
        "server_cycle_seconds": server.opt.timestep * args.server_substeps,
        "limitation": "Runtime overrides and the policy's original training environment require separate verification",
    }, indent=2))


if __name__ == "__main__":
    main()
