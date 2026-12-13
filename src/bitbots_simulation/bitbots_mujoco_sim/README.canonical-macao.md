# Canonical Macao adaptation

Pair this client with server `fix/HSL_features_Macao` at `8800697` plus the
single native PiPlus replacement. This supersedes the earlier **model-only
baseline** investigation; its `GS + Pen` bridge and unbudgeted team-communication
mode are not part of this branch.

## Contract

The match target is Small Foundation with four players per team. The local
runner defaults to `config/macao_4v4.yaml`; the smaller roster is diagnostic.
The canonical server already supplies the matching player limit, field and ball.
No server-rule change is needed to run this roster.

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
- The focused client checks passed: 104 tests covering native model dynamics,
  optical TF, motor feedback, full GS conversion, Small roster/ball contracts,
  four-player formation and launch composition.
- The repository Pixi build task built the native motion, perception and match
  dependency closure successfully (49 packages). The paired adaptation packages
  were then rebuilt from this branch's sources.
- The opt-in TCP check passed for both teams and received actual rendered frames.
- `test/check_canonical_ros_network.py` passed at native camera resolution,
  receiving real RGB, valid metric depth, CameraInfo, joint/IMU feedback, clocks
  and full GameState over TCP and DDS. Head commands changed measured feedback.
  The helper can use `--resolution` for a smaller diagnostic image.
- The previously unavailable launch-composition checks now pass after building
  the native package closure.
- A real HCM/ONNX stand-walk-stop probe passed against unchanged canonical Small
  physics. It ran for 30 simulation seconds, walked approximately 0.74 metres,
  and stayed below approximately eight degrees of tilt throughout the probe.
- An eight-client Small 4v4 RGB-D run reached Initial, Ready, Set and Playing in
  every domain. All clients received images and produced real image detections,
  line clouds, localization estimates and HCM commands. Four clients produced
  kick-policy motor goals. No client exited during observation; maximum observed
  tilt stayed below 24 degrees. This used a reduced camera resolution for the
  multiplayer diagnostic; native resolution was checked separately above.

The multiplayer probe is a short integration run, not a complete two-half match,
localization-accuracy evaluation, goal-scoring test or kick-success benchmark.
The presence of kick motor goals does not establish ball contact.

The archived Windows export initially lost executable permissions and retained
CRLF shebangs. Restore Git executable modes and LF script headers when transferring
such an archive, then rebuild the affected native package. These were environment
repairs, not changes to the robot, policy or team-communication implementation.
The normal installation path is a Linux Git checkout.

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

Run `test/check_canonical_policy.py` with the server checkout, its Python executable
and a log directory. Use an unused ROS domain and the same Cyclone DDS environment
as the local match runner. It checks HCM standing, follows a 3 m goal using the
default path controller and symbolic localization, then measures the settled
position and stop motion. Server pose is used for scoring. The probe also logs
the localization pose and motion odometry, with odometry aligned once at walk
start for comparison.

The finite headless Small 4v4 check is
`../bitbots_macao_match/test/check_canonical_match.py`; supply the client checkout,
server checkout and server Python executable. It checks domains before starting
the existing roster, and requests kickoff through the server's existing monitor
protocol. It does not add an automatic-kickoff implementation to the server.

## Questions that require team coordination

- Configured placement now runs once per regular/extra-time phase, only in
  Initial. It uses the server's HOME/AWAY order and canonical phase changes to
  resolve sides, then waits for a newer torso-position/orientation sample to
  confirm the beam. Own absolute pose is used for that confirmation only.
  Arbitrary manual side changes are not advertised in GS and cannot be inferred
  from phase alone. Joining during active play does not trigger a beam.
- Initial placement clears earlier motor targets and rejects commands stamped
  before confirmation. This is not complete recovery of localization, odometry
  and behavior after an arbitrary relocation or repeated penalty placement.
- The adapter drains all announced RGB-D frames before replying, preserves
  capture timestamps and rejects repeated, future or mismatched frames. An
  unavailable selected image stream raises an explicit error; it does not
  silently switch to See.
- Native HCM publishes partial commands from animations and learned control on
  different schedules. The adapter validates sensor/placement timestamp bounds
  and keeps native command-expiry behavior. It does not freeze simulation time
  while waiting for an exact-stamped command on every cycle: that prevents the
  native startup animation's simulated-time wait from completing. Full
  deterministic coordination across native producers remains unverified.
- Team UDP communication is outside the simulator's speaker channel. The server
  message budget is supplied, but whether external UDP must consume it needs a
  competition policy; this adapter does not invent debits or bypass the budget.
- Native Bit-Bots and canonical server use different physics integration
  settings. Keep canonical settings and validate policy behavior before changing
  server physics. Repeated falling is a runtime acceptance issue, not proof that
  a model-name or camera mapping is wrong.
