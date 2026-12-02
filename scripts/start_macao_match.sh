#!/usr/bin/env bash
# Run from this repository's Pixi environment, using a dedicated domain per robot.
set -Eeuo pipefail
: "${ROS_DOMAIN_ID:?Set ROS_DOMAIN_ID to the dedicated domain for this robot}"
cd "$(dirname "$0")/.."
export PYTHONPYCACHEPREFIX="${PYTHONPYCACHEPREFIX:-$PWD/.pixi/qualified-module-cache}"
pixi run -e default ros2 run bitbots_macao_match check_domain
exec pixi run -e default ros2 launch bitbots_macao_match macao_match.launch.py "$@"
