# Model-only server migration: motion boundary

This is the first migration stage, not full-match acceptance. It changes the
motion bridge and Initial placement. Match-state conversion, launch orchestration,
localization accuracy and motion-policy acceptance remain separate stages.

## Explicit server contracts

| Selection | Purpose | Motion wire names | Placement |
| --- | --- | --- | --- |
| `server_model:=BitBotsPiPlus` | Model-only server; default for the motion launch files | Model-native sensor and actuator names | `GS.pm=Initial`; team-relative pose; server mirrors the right team |
| `server_model:=PiPlus` | Older customized integration server only | Legacy sensor and actuator names | Older `GS.s/TI.side` convention |

The model-only server still contains its original PiPlus resource. Selecting that
resource does not make it equivalent to the old customized integration model.
Do not use the legacy option to bypass a mismatch on the new server.

No automatic model detection or fallback is performed. A mismatched sensor set
is rejected. RGB-D is rejected before connecting when the model-only contract is
selected. The legacy RGB-D implementation remains available explicitly.

The existing full-match launch explicitly retains the legacy selection because
its GS conversion has not yet migrated. `pixi run macao` is therefore **not** a
validated entry point for the model-only server at this stage.

## Startup ownership and placement

Each robot retains one agent TCP connection. Raw perceptions, motion feedback,
clock publication and commands share it. High-level ROS interfaces are unchanged.

Placement resets joint positions. The pre-placement sample cannot be used as a
post-placement position target. The bridge now sends placement and synchronization
in one reply, discards that pre-placement sample, and waits for a fresh sample
before publishing feedback or enabling startup pose hold.

On the model-only server, startup hold requires an explicit `initial_beam`.
The model's spawn reference coordinates are not assumed to be a safe reset pose.
The adapter-only launch can inspect feedback without enabling startup hold.
The policy launch requires the caller to supply an Initial placement appropriate
for the match. Placement is never repeated during live play.

Do not change joint axes, signs, gains, model references or physical timestep to
compensate for a wire-name or startup-order error. Those require separate evidence.

## Validation

Use the repository Pixi environment and tasks. Build the ROS messages and adapter
before running the ROS tests. The following focused tests cover pure protocol,
motor command expiration and native model boundaries:

```sh
pixi run -e default python -m pytest -q \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_motion.py \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_piplus_model_contract.py
```

Set `MACAO_SERVER_MODEL` to the selected server's robot XML to enable actual
model checks. Otherwise those checks explicitly skip. Mass, inertia, joint axes,
limits and collision geometry remain strict comparisons with the native model.
Exported visual mesh centres/bounds are not collision geometry. RGB-D camera checks
are separate and explicitly skip when the selected model has no such camera.
Symbolic camera FK checks continue to run independently.

For an isolated running model-only server, set `MACAO_TEST_AGENT_ENDPOINT` to
its agent host and port, then run:

```sh
pixi run -e default python -m pytest -q \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_model_only_server_tcp.py
```

This registers simulated robots, checks placement and sends joint commands.
Do not point it at a shared match. Ground-truth torso position is inspected only
inside the test to verify left/right placement, never fed into robot localization.

After building the ROS packages, also run:

```sh
pixi run -e default python -m pytest -q \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_ros_feedback.py
```

That suite includes a startup exchange test: one reply per perception, placement
sent once, no publication of the stale pose, and hold initialized from fresh data.
It also checks incompatible startup configurations fail before a TCP connection.

Passing these checks does not prove standing, walking, kicking, complete GS/Pen
conversion, team communication, GUI performance or a full autonomous match.
Record missing prerequisites and failed commands rather than counting unrun ROS
tests as passed. Detailed reproduction and validation outcomes belong in the Git
commit bodies so they remain tied to the tested source revisions.

## Migration-stage outcome

The focused motion/model/live-TCP/symbolic-mapping run passed. A separate pure
regression run for the legacy game-state converter, roster/network configuration
and vision interop also passed. The latter disabled automatic pytest plugin loading
only for the named pure tests: ROS launch discovery otherwise imports unrelated
ROS test modules before collecting them. This does not count as a ROS test run.

The separate server workspace initially failed at compiler discovery because
its locked GCC package was unavailable. Validation subsequently reused the user's
existing Ubuntu VM environment and its previously built ROS messages and adapter
resources. The new source was loaded explicitly while preserving the activated
Python search path. Both the protocol and ROS feedback suites passed, including
the new startup-exchange regression and startup capability checks.

An earlier transfer helper overwrote PYTHONPATH and hid the existing generated
messages. Correcting that helper resolved the import failures without installing
dependencies or fabricating messages. The successful runner prints both the ROS
message path and the selected new source path before running the tests.

This validates node-level tests against existing installed model resources, not
a clean build of the whole branch, a real ROS-to-server network exchange, DDS
delivery, or motion-policy acceptance. Several network/publication dependencies
are mocked in the node tests. Those additional integration gates remain open.

## Native match-state decoder

`bitbots_macao_match/model_only_state.py` decodes the baseline server's native
`GS` and per-player `Pen` perceptions independently of the legacy `TI`/`RI`
converter. Its play modes are checked against the paired server enum and its
packets against the actual server serializer. Ready uses the explicit kickoff
owner; scoring pauses are stopped states, not restarts for the scoring side.
Set-play stopping and local sit-out penalties remain separate facts.

The result intentionally is not a complete `GameState` message. The baseline
wire does not supply the game half, remaining phase/action clocks, a full player
roster, penalty reasons, cards, or a team message budget. These fields are not
invented. With `server_protocol:=model-only`, the adapter publishes a dedicated
`rcss/native_game_state` JSON envelope consumed by the behavior and localization
game-status capsule. It does not publish an incomplete full `GameState`.
Unsupported clock getters fail explicitly. Consumers use native play modes for
open-play/penalty-shoot behavior; the match half remains unavailable. Invalid or
stale updates stop the adapter and consumer; valid input can recover.

Native team communication explicitly uses the local sit-out flag and wall-clock
freshness. The simulator has no GameController message-budget contract, so this
mode applies the existing configured UDP send rate, message-size and lifetime
limits without synthesizing a budget. The legacy budget gate remains selected
for the legacy protocol. This mode must not be used as a real-robot competition
budget policy.

The local runner selects the baseline CLI and native robot model explicitly:

```sh
pixi run -e default macao --server-protocol model-only --players 3
```

Wait for all clients to connect and place, then use the baseline viewer's kickoff
key to enter Ready. The runner does not pass the old server's team registration,
automatic kickoff or RGB-D flags to this baseline. Headless automatic kickoff is
not implemented; incompatible requests fail before launching any process.
The default protocol remains legacy for existing commands.

An isolated real TCP/DDS smoke check is also available. Start only the native
server on a dedicated local agent port, then run the helper below in Pixi. It
registers two test robots and commands a simulated head joint; do not run it
against a shared match. It records a JSON result and child logs under `log/`.

```sh
pixi run -e default python \
  src/bitbots_simulation/bitbots_macao_match/test/check_model_only_ros_network.py \
  . ISOLATED_LOCAL_AGENT_PORT
```

This checks real joint/IMU/clock messages, DDS publication of decoded native
GS/Pen, and a ROS command returning as observed joint movement. It keeps the
server in Initial and does not claim Ready, PlayOn, standing, walking, kicking,
UDP teammate exchange or complete-match acceptance.

Run the pure contract checks in the Linux Pixi workspace with the paired server
source on the Python import path:

```sh
pixi run -e default python -m pytest -q \
  src/bitbots_simulation/bitbots_macao_match/test/test_model_only_state.py \
  src/bitbots_simulation/bitbots_macao_match/test/test_game_state.py
```

The legacy serializer check skips explicitly when the selected server has no
`TeamInfo` contract; the native serializer check runs against that server.
Host Python checks cover pure decoding only and do not replace Linux Pixi,
generated ROS message, DDS, motion, or full-match validation.
