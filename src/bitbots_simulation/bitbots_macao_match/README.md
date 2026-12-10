# Macau match composition

For installation and the local match command, see the [quick start](../../../README.md#澳门赛仿真快速开始).

## Validation scope

- The symbolic 3v3 reached READY, SET, and PLAYING with six native PiPlus clients. The viewer was closed and a new roster joined using the same domains.
- Ball-out tests covered a walking and a kicking PiPlus in the same match. The referee stop interrupted the kick and both robots stayed upright through play resumption.
- The 5v5 roster and teammate exchange have been exercised. A full match through both halves is pending.
- The RGB-D bridge and its ROS interfaces have been exercised. A full multiplayer RGB-D match and GPU performance on specific laptop models are pending.
- Symbolic localization can drift near the lines. An isolated 3v3 recorded robots crossing the goal line while their estimated poses and targets were still inside the pitch. The planner can also produce targets or waypoints beyond a touchline.

This package adapts server GS observations to the existing GameState interface.
It subscribes to the shared client's raw perceptions, never to another TCP connection.
The watchdog uses wall time and asserts the HCM stop input before the first valid
state, after malformed state, and while the server is unavailable. No synthetic
playing state or map transform is published.

The converter accepts the legacy `GS.s/TI/RI` format and the
`BitBotsPiPlus` server's compact `GS.pm` and per-agent `Pen` messages.
The compact feed reports elapsed play time, team sides, scores, restarts and
this agent's sit-out. Regular half, remaining clocks, penalty reason, cards and
teammate status are unavailable and omitted by the converter. The ROS message
type still supplies its defaults for omitted fields. The compact feed also
lacks a goalkeeper field for checking the configured formation.

The model-only converter tests use [captured server packets](test/fixtures/model_only_server.sxp)
from server commit `e52e863` on `hsl_s_26` with the default rules. The capture
retains verbatim `time`, `GS` and `Pen` expressions from the agent TCP payload.
It includes Initial with one or both teams registered, Ready, right kickoff,
and PlayOn. During the right kickoff, placing the defending left agent in
the centre circle through the monitor caused the referee to issue a sit-out.
The full-match launch continues to select the legacy server contract.

Copy `config/macao_match.example.yaml`, fill it from the actual server and team
configuration, then run through Pixi:

```sh
pixi run -e default build --packages-up-to bitbots_macao_match
export ROS_DOMAIN_ID="$MATCH_DOMAIN"
bash scripts/start_macao_match.sh match_config:="$MATCH_CONFIG" host:="$MATCH_HOST" port:="$MATCH_PORT"
```

The default composition starts motion, description, symbolic vision, game state,
head control, kinematic odometry, footprint, ball filtering and robot filtering.
Localization, planning, behavior, team communication and kicking are explicit
launch switches. Enabling behavior requires localization and planning.
Symbolic intersections are sparse observations, not a dense image line mask;
enabling their localization input is experimental until validated on the field.
This launch does not establish that a full match has passed acceptance.

The symbolic line cloud is transformed into `base_footprint` at acquisition
time before reaching native localization. It contains observed intersection
points only. Camera-frame balls and robots retain their original coordinates.

## RGB-D mode

Start the matching native PiPlus server with RGB-D enabled. The Macao development
match uses the HSL Middle field and rules:

```sh
rcssservermj --field hsl_m_26 --rules mf_26 --sequential --no-render --rgbd
```

Select `vision_mode:=rgbd` for one robot:

```sh
bash scripts/start_macao_match.sh match_config:="$MATCH_CONFIG" host:="$MATCH_HOST" port:="$MATCH_PORT" vision_mode:=rgbd
```

For the team runner below, add `--vision-mode rgbd`. Use `symbolic` to select
server `See` observations. Each robot keeps one TCP connection for motion, game
state and the selected visual input.

The RGB-D bridge publishes rectified color, registered depth in metres and
`CameraInfo` on the existing `zed/zed_node` topics. The three messages share
the server capture timestamp and the PiPlus left-eye frame
`dancer_camera_optical_frame`. The existing Bit-Bots detector uses the color
image, and the existing projection nodes use its detections and camera
calibration. Depth is published on `zed/zed_node/depth/depth_registered` for
consumers that use depth. For a different ball than the HSL Middle preset, set
`rgbd_ball_diameter` in the match configuration to the server ball diameter in metres.

Verify the image stream with `pixi run -e default ros2 topic hz /zed/zed_node/rgb/image_rect_color`
in the robot's ROS domain. For an end-to-end check, confirm that
`balls_relative` and `line_mask_relative_pc` update when the ball and field lines
enter the robot's view.

An optional `initial_pose` is a configured placement prior in the team's field
frame. The shared client requests that placement only in server Initial; the
localization handler uses the same prior at startup. It is never updated from
server ground truth, and is not reused as a known pose after in-play removal.

## Team runner

For multiple robots, run the shared Zenoh router once, then use the team runner
from the activated Pixi environment:

```sh
pixi run -e default zenoh
# In another terminal:
pixi run -e default ros2 run bitbots_macao_match run_team "$MATCH_TEAM_CONFIG" --host "$MATCH_HOST" --port "$MATCH_PORT" --logs "$MATCH_LOG_DIR"
```

`config/macao_demo_1v1.yaml` is a development fixture with two complete autonomous
clients; it requires the corresponding field and rule preset on the server.
Replace its settings with the organizer's configuration for a real event.
The runner validates the full configured roster, opposing identities and domain
ownership before starting clients; a failed client stops the other launches.
Use `check_domain --running` in each robot's domain to audit ownership.

### Multi-robot cooperation

Start the paired server on HSL Small with the roster's blue and red team names.
The 3v3 rule preset matches the three-player roster on this pitch. For 5v5, use
`--field hsl_m_26 --rules ma_26` and `macao_5v5.yaml` in the commands below.

```sh
rcssservermj --field hsl_s_26 --rules mf_26 --teams BitBots AuditRival --sequential --auto-kickoff
```

Start the shared ROS router as above, then launch the matching roster with the
native teammate channel enabled:

```sh
pixi run -e default ros2 run bitbots_macao_match run_team \
  src/bitbots_simulation/bitbots_macao_match/config/macao_3v3.yaml \
  --host "$MATCH_HOST" --port "$MATCH_PORT" --teamcom --logs "$MATCH_LOG_DIR"
```

`macao_5v5.yaml` provides the five-player lineup. These rosters hold the
robot configurations inline. Edit the team identity blocks to rename teams or
change their numeric IDs. Edit a player's `role`, `position_number`, and
team-relative `initial_pose` and `penalty_return_pose` in its own entry. The
runner writes the effective per-player configurations next to the logs.
For these complete rosters, `--auto-kickoff` waits for every player's configured
initial placement before awarding the opening kickoff to the blue team and
entering READY. The native Bit-Bots behavior walks to the active or passive
role positions during the full READY interval. The referee then enters SET and
releases play. Use a manual kickoff for rosters without configured initial placements.
On Windows with WSL, build and run both checkouts from the Linux filesystem
(for example, under `~/src`). The multi-robot MuJoCo scene loads its meshes
from the server checkout while players join.

Each robot retains its own ROS domain and its own TCP connection to the
simulator. The original Bit-Bots UDP/Protobuf channel exchanges pose, ball,
strategy and time-to-ball as `team_data`. Formation and path planning use
fresh teammate observations. The goalkeeper jersey is checked against the
server's `TI.gk`. When the formation has a goalkeeper slot, it uses that jersey
while the player is available.

The default teammate network is loopback, with one port per jersey and the
native team ID offset. The runner checks for collisions before launching.
Supply a `team_communication` override for a custom network. Loopback teammates
use the same ordered `local_target_ports` list. The server's current `TI.side`
indicates how a team-relative lateral placement is converted for `beam`.

To check cooperation, inspect `team_data` in a robot's ROS domain for the other
jerseys on its side. Inspect `debug/dsd/body_behavior/dsd_stack` during play
for the dynamic formation role consumed by the body behavior.

Use matching native Pi+ server and client revisions. Each robot needs a separate
ROS domain, and exactly one simulation clock per domain. GS team
names and numeric team IDs must be consistent across the match. The adapter
requires the configured own roster to be present; incomplete team information
keeps the robot stopped instead of guessing missing teammates' penalties.

### Referee stops

The match launch enables `balance_on_game_stop` for HCM and the motion policies.
When the GameState adapter publishes a stop, the walking policy requests zero
velocity and settles into its standing phase while keeping control of the legs.
The client aborts pending and active kick goals and discards velocity commands
received during the stop. If a kick is already in motion, HCM briefly lets the
kick policy stabilize with zero drive and strike targets before transferring
control to the walking policy. Play resumes with fresh commands after the
adapter clears the stop. HCM fall detection continues to take priority.

## Server–client protocol

Use the agent TCP port specified by the server's `--aport` as the client's
`port` or `--port`. The team and player sent during registration come from
`identity.team` and `identity.player`. The same connection carries commands,
motion feedback, referee information and the selected vision input.

| Server wire interface | Bit-Bots interface |
| --- | --- |
| `(init PiPlus TEAM PLAYER)` | Registration of the native PiPlus model for the configured team and player. |
| `(beam x y yaw)` | Initial placement. The match configuration uses team-relative metres and radians. The client converts the lateral coordinate to the server's world coordinate using `TI.side` and converts yaw to degrees. |
| `(HJ (n q_hj1)(ax ...)(vx ...)(tau ...))` and `(he1 q dq kp kd tau)` | Example for `head_yaw_joint`. Angles and angular rates are degrees and degrees/s on the wire and radians and radians/s in ROS. Torque uses Nm. The full binding is in `bitbots_mujoco_sim/rcssservermj_piplus.py`. |
| `quat/torso_quat`, `GYR/torso_gyro`, `ACC/torso_acc` | `imu/data` in `base_link`. Quaternion fields are read in `w x y z` order, gyro is converted to radians/s, and acceleration stays in m/s². |
| `(time (now ...))` | `/clock` and the timestamps for motion feedback, referee state and symbolic vision. The matching server preserves the MuJoCo clock precision. |
| `GS`, including `TI.n` and `RI.id` | `gamestate` and `game_controller/stop_msg`. Team names and player numbers are taken from the wire, with numeric competition team IDs provided by match configuration. |
| `See` observations with `pol` | Symbolic ball, robot and field observations in `dancer_camera_optical_frame`, using metres in ROS. |
| `(RGBD (n rgbd) (f ...))`, followed by a separate RGB-D binary packet | RGB, registered depth and `CameraInfo` share the left-eye frame and binary capture timestamp. The camera name and frame number must match the announcement. |
| `(syn)` | One command batch per text perception, including empty batches. Image packets do not trigger an extra batch. |

The TCP envelope is a four-byte big-endian length followed by one payload.
Text uses UTF-8, and RGB-D v1 uses a little-endian header and depth samples.
The paired server is on the `feat/macao-match-integration` branch of
[dancer-rcssservermj](https://github.com/ZJUDancer/dancer-rcssservermj/tree/feat/macao-match-integration).
It includes the perception clock precision fix in `src/rcsssmj/sim/simulation.py`.
The client's `startup_socket_timeout` launch argument covers initial scene
preparation. The team runner defaults to 75 seconds for the first packet and
30 seconds between packets to accommodate scene rebuilds as players join.
Use `--startup-socket-timeout` and `--socket-timeout` to adjust those limits.
`--startup-hold-timeout` (75 seconds by default for the team runner) covers
startup of the native motion controller after the first simulator feedback.
The game-state and motor-command watchdogs keep their own shorter limits.

`test_piplus_model_contract.py` can load the exact server model when
`MACAO_SERVER_MODEL` is set to its `resources/robots/PiPlus/robot.xml`. It verifies
the sensor and actuator bindings for every joint and the pose of the left eye.
