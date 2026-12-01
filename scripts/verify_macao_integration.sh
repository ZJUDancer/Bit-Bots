#!/usr/bin/env bash
# Offline/model/ROS-interface acceptance only; does not start robot controllers.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
if [[ $# -ne 1 || ! -f "$1" ]]; then
  echo "Usage: bash scripts/verify_macao_integration.sh /absolute/path/to/server/PiPlus/robot.xml" >&2
  exit 2
fi
export MACAO_SERVER_MODEL
MACAO_SERVER_MODEL="$(realpath "$1")"
command -v pixi >/dev/null
pixi run -e default build --packages-up-to bitbots_macao_vision bitbots_ball_filter --parallel-workers 2
pixi run -e default pytest -q \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_motion.py \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_piplus_model_contract.py \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_ros_feedback.py \
  src/bitbots_simulation/bitbots_macao_vision/test \
  src/bitbots_world_model/bitbots_ball_filter/test/test_visibility.py \
  src/bitbots_world_model/bitbots_ball_filter/test/test_ball_chain_ros.py \
  src/bitbots_world_model/bitbots_ball_filter/test/test_tf_buffer_lifecycle.py

audit_temp="$(mktemp -d)"
trap 'rm -f "$audit_temp/native.urdf" "$audit_temp/macao.urdf"; rmdir "$audit_temp"' EXIT
model_source=src/bitbots_robot/piplus_description/urdf/pi_plus_22dof.urdf.xacro
pixi run -e default xacro "$model_source" dancer_camera:=false > "$audit_temp/native.urdf"
pixi run -e default xacro "$model_source" dancer_camera:=true > "$audit_temp/macao.urdf"
pixi run -e default python - "$audit_temp/native.urdf" "$audit_temp/macao.urdf" <<'PY'
import sys
import xml.etree.ElementTree as ET
for index, path in enumerate(sys.argv[1:]):
    root = ET.parse(path).getroot()
    joints = root.findall('joint')
    children = [joint.find('child').get('link') for joint in joints]
    assert len(children) == len(set(children)), 'Duplicate TF child in expanded URDF'
    names = {joint.get('name') for joint in joints}
    assert ('waist_yaw_joint' in names) == (index == 1)
    assert ('dancer_camera_optical_joint' in names) == (index == 1)
print('Both actual xacro expansions passed structural checks')
PY
pixi run -e default ros2 launch bitbots_macao_vision piplus_motion_vision.launch --show-args
echo "Interface/model checks complete. Standing, walking and DDS simulation acceptance remain separate."
