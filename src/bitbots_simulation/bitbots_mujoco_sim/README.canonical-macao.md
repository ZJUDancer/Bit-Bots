# Canonical Macao adaptation

Pair this client with server `fix/HSL_features_Macao` at `8800697` plus the
single native PiPlus replacement. This supersedes the earlier **model-only
baseline** investigation; its `GS + Pen` bridge and unbudgeted team-communication
mode are not part of this branch.

## Contract

- Register `PiPlus`. Use native joint sensor/motor names, with existing ROS joint
  names and units unchanged. There is no old/new model auto-detection.
- Beam only in Initial. Canonical GS serializes HOME then AWAY; the initial
  first-half mapping places HOME left. Convert team-relative y to world y from
  that ordering. Refuse non-first-half opening placement because the wire does
  not expose arbitrary side changes. Do not infer side from live pose truth.
- Send beam, RGB-D subscription and sync in one reply. Wait for fresh feedback
  before publishing or initializing the pose hold.
- RGB-D uses the existing `rgbd` subscription and binary format. Transmit RGB
  and depth, then publish the existing image/CameraInfo topics and native optical
  TF. The model camera is taken from native `pi_plus.xml`, not K1's numbers.
- Use the existing full GS/TI/RI converter, remaining clocks, player penalties,
  and team message-budget gate. No synthetic GameController values are added.
- The local runner uses canonical CLI flags and explicit matching field/rules.
  It does not pass unsupported team-registration or auto/manual-kickoff flags.
  Local kickoff uses viewer K/J; headless auto kickoff is not implemented.

## Validation

Use the existing Linux Pixi default environment; do not change the lockfile.
Build affected packages using the repository build task. Focused checks:

```sh
pixi run -e default python -m pytest -q \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_motion.py \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_piplus_model_contract.py \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_ros_feedback.py \
  src/bitbots_simulation/bitbots_macao_match/test/test_game_state.py
```

Set `MACAO_SERVER_MODEL` to the paired server's PiPlus XML for geometry checks.
For the opt-in live TCP test, start an **isolated** canonical server with RGB-D,
set `MACAO_TEST_AGENT_ENDPOINT=HOST:PORT`, and run
`test_canonical_server_tcp.py`. It registers simulated robots and controls head
joints; it does not prove standing, walking, kicking or complete-match stability.

### Recorded validation of this pair

The isolated Linux run on the lab GPU machine used the existing Pixi default
environment and a separate server runtime; the client dependency lock was unchanged.

- The complete server suite passed: 146 passed, 7 skipped. The skipped optional
  graphics checks are not counted as renderer acceptance.
- The focused client checks passed: 95 tests covering native model dynamics,
  optical TF, motor feedback, full GS conversion and roster/ball contracts.
- The affected simulation, vision-adapter and match packages built successfully
  with the repository Pixi build task.
- The opt-in TCP check passed for both teams and received actual rendered frames.
- `test/check_canonical_ros_network.py` passed at native camera resolution,
  receiving real RGB, valid metric depth, CameraInfo, joint/IMU feedback, clocks
  and full GameState over TCP and DDS. Head commands changed measured feedback.
  The helper can use `--resolution` for a smaller diagnostic image.
- The two additional launch-composition checks could not complete in this
  partial install: native `bitbots_odometry` and other full-stack package shares
  were unavailable. A complete launch and multiplayer policy run remain pending.

The network helper commands the head while following measured body-joint angles;
it deliberately does not run HCM or a balance policy. It records each depth frame
and IMU orientation. Valid depth must be present across multiple frames; an
all-invalid last frame after a passive fall is recorded, not treated as valid
depth or hidden by fabricated values. RGB-D is therefore an interface acceptance
result here, not a claim of stable standing or a complete match.

Run the standalone real-network check in an isolated ROS domain:

```sh
pixi run -e default python \
  src/bitbots_simulation/bitbots_mujoco_sim/test/check_canonical_ros_network.py \
  /path/to/Bit-Bots /path/to/dancer-rcssservermj /path/to/server/.venv/bin/python
```

The script starts its own simulator and test clients and cleans up its processes.
It writes frame statistics, images and process logs under the client's `log/`.

## Questions that require team coordination

- Arbitrary side changes / reconnecting after halftime: GS has no team-side
  field. The current supported initial placement is a fresh first-half match.
- Team UDP communication is outside the simulator's speaker channel. The server
  message budget is supplied, but whether external UDP must consume it needs a
  competition policy; this adapter does not invent debits or bypass the budget.
- Native Bit-Bots and canonical server use different physics integration
  settings. Keep canonical settings and validate policy behavior before changing
  server physics. Repeated falling is a runtime acceptance issue, not proof that
  a model-name or camera mapping is wrong.
