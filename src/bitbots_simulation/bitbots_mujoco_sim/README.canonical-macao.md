# Canonical Macao adaptation

Use ZJUDancer/dancer-rcssservermj branch `feat/piplus-main-integration`
with this client. It carries the native PiPlus model on the shared main server.
From a built Linux workspace, start Small 4v4 with the paired executable:

```sh
pixi run -e default macao --server /path/to/dancer-rcssservermj/.venv/bin/rcssservermj
```

Add `--vision-mode rgbd` for rendered images. Wait for all players to confirm
placement before pressing K (left kickoff) or J (right kickoff) in the viewer.

## Contract

The match target is Small Foundation with four players per team. The local
runner defaults to `config/macao_4v4.yaml`; the smaller roster is diagnostic.
The canonical server already supplies the matching player limit, field and ball.
No server-rule change is needed to run this roster.

- Register `PiPlus`. Use native joint sensor/motor names, with existing ROS joint
  names and units unchanged. There is no old/new model auto-detection.
- Beam once during Initial in each regular or extra-time half. GS lists HOME
  then AWAY. HOME starts on the left and changes sides at each standard switch.
  Convert team-relative y to world y. The server handles x and yaw.
- Send placement, any pending subscription, reset targets and one sync together.
  Wait for fresh placement confirmation before publishing sensor feedback.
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

### Reproducing the integration checks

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
