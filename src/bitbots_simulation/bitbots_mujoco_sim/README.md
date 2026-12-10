# RCSSServerMJ motion adapter

> This branch targets the canonical Macao server with the native PiPlus model.
> Read [the current pairing and validation scope](README.canonical-macao.md)
> first. Older server revisions and runtime results below are historical and
> do not establish acceptance of this new pair.

The `rcssservermj_motion` node connects one PiPlus robot to an external RCSSServerMJ match.
It publishes the same ROS messages used by the native simulator and accepts the same
position commands. The robot's behavior, motion policies, and hardware control manager (HCM)
can continue to use their existing interfaces.

Use [Run with the Bit-Bots motion policy](#run-with-the-bit-bots-motion-policy) to stand and walk.
Use [Run the adapter by itself](#run-the-adapter-by-itself) to inspect the connection or debug individual joints.

## Start the server

Use `dancer-rcssservermj` branch `fix/HSL_features_Macao` at commit `ded2a03`.
Use its own Python 3.11 or newer environment in the **server repository root**.
The adapter consumes the PiPlus `HJ`, `quat`, `GYR`, and `ACC` motion perceptions.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -e '.[ogl]'
```

Start Middle Foundation in real-time mode so ROS tools can observe the data.

```sh
.venv/bin/rcssservermj --rules mf_26 --sequential --realtime --no-render
```

## Start the ROS router

Use Linux and install Pixi as described in the [workspace README](../../../README.md).
Use the **Bit-Bots repository root** for the rest of the commands.
Set the same isolated ROS domain in every Bit-Bots terminal for this run.

```sh
export ROS_DOMAIN_ID=67
```

For the default Zenoh RMW, start the router in one terminal. Wait for `Started Zenoh router` and leave it running.

```sh
pixi run -e default zenoh
```

## Run the adapter by itself

Build the adapter and start it from the **Bit-Bots repository root** after the server and router are ready.

```sh
pixi run -e default build --packages-up-to bitbots_mujoco_sim
pixi run -e default ros2 launch bitbots_mujoco_sim rcssservermj.launch
```

The launch file exposes `host`, `port`, `team`, `player_number`, and `publish_clock`.
Use `arg:=value` to match the server and roster. Keep a single clock publisher per ROS domain.
Consumers that need the server clock should run with `use_sim_time:=true`.
Keep the adapter as the only simulator providing motion topics in that domain.

## Verify the connection

Wait for the adapter to report PiPlus joint and IMU feedback. Inspect these messages from a
separate terminal in the same ROS domain.

```sh
pixi run -e default ros2 topic echo /joint_states --once
pixi run -e default ros2 topic echo /imu/data --once
pixi run -e default ros2 topic echo /clock --once --qos-reliability best_effort
```

With no motion publisher, the adapter receives state and returns cycle acknowledgements.
In a simulator-only ROS domain, a manual command to drive the simulated head can verify
position control before starting the HCM.

```sh
pixi run -e default ros2 topic pub -r 20 /joint_command bitbots_msgs/msg/JointCommand \
  '{joint_names: [head_yaw_joint], positions: [0.15]}'
```

While the publisher is running, check `/joint_states` again. Look up
`head_yaw_joint` in `name` and compare the matching value in `position` with the
target. Stop the publisher with Ctrl+C. The command-expiry test below checks the
release packet sent when commands stop.

## Run with the Bit-Bots motion policy

Build the motion packages and the PiPlus animation resources from the **Bit-Bots repository root**.
The build uses the ONNX files already in the repository.

```sh
pixi run -e default build --packages-up-to \
  bitbots_mujoco_sim bitbots_hcm bitbots_rl_motion bitbots_animation_server piplus_animations
```

Follow [Start the server](#start-the-server) and [Start the ROS router](#start-the-ros-router).
Use `--render` in place of `--no-render` if the server host has a graphical session and you want
to see the robot. Start the integrated launch in the **Bit-Bots repository root** with the same
`ROS_DOMAIN_ID`.

```sh
pixi run -e default ros2 launch bitbots_mujoco_sim rcssservermj_policy.launch.py
```

This launch starts the adapter, the animation server, the native HCM, and the original walking
and get-up policy nodes. The walking policy uses the existing CPU configuration.
It reads `joint_states` and `imu/data`, then publishes `walking_motor_goals` for HCM to arbitrate.
The adapter holds the first measured PiPlus pose while HCM starts, then hands the joints over
on the first valid `joint_command`. If you change the server's agent port, pass `port:=...`.
Keep one launch instance per ROS domain. The adapter publishes `/clock` for the motion nodes.

Verify that the walking policy has taken over by waiting for a goal in a separate terminal.

```sh
pixi run -e default ros2 topic echo /walking_motor_goals --once
```

The robot should settle into a standing posture without a velocity publisher. To test low-speed
forward walking, publish continuously from the same ROS domain.

```sh
pixi run -e default ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.08}}'
```

Press **Ctrl+C** in the publisher terminal. The policy requests a stand when the velocity command
expires. Give it time to finish the current step. The robot should settle again and `/clock` should
continue advancing. `walk_cmd_vel_timeout` is the allowed gap between velocity messages in wall time.
Non-finite velocity inputs also request a stand.

If the simulator pauses briefly, `/clock` and policy inference pause with it. On resume a stale
velocity command is treated as a stand request. If the server disconnects, the connection times out,
or a motion process exits unexpectedly, the integrated launch stops its nodes and returns a failure.
Start a new launch after the server is available again.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| Connection refused | Check the server log and match the adapter's `host` and `port` to the server's agent listener. A Python node still importing at shutdown may also print `KeyboardInterrupt`. |
| The adapter reports missing PiPlus feedback | Check that the server loaded its PiPlus model and emitted the symbolic motion fields listed above. |
| The adapter reports feedback but ROS tools see no topics | Check that the Zenoh router is running and all ROS terminals use the same `ROS_DOMAIN_ID`. |
| Joint feedback arrives but the manual target has no effect | Check that the command publisher is running in the same ROS domain and the joint name exists in `/joint_states`. |
| Integrated launch reports no `joint_command` during startup | Check the HCM and animation logs and build `piplus_animations`. `startup_hold_timeout` specifies the wall-time limit for the initial pose hold. |
| Walking does not start after velocity is published | Wait for `/walking_motor_goals`. Check `/robot_state` and the HCM log for startup, a fall, or get-up in progress. |

## Motion interface

| Topic | Message | Behavior |
| --- | --- | --- |
| `joint_states` | `sensor_msgs/JointState` | Position in radians, velocity in radians per second, and measured actuator effort in N·m from Macao's `HJ.tau`. Effort is empty for frames that lack a complete set. |
| `imu/data` | `sensor_msgs/Imu` | Torso orientation, angular velocity in radians per second, and linear acceleration in metres per second squared. Uses the same timestamp as the joints. |
| `/clock` | `rosgraph_msgs/Clock` | Simulation time from the server when enabled. |
| `joint_command` | `bitbots_msgs/JointCommand` | Position targets with per-joint PD gains. Missing or non-positive gains use the native Pi Plus simulation model defaults. |

The native Pi Plus position controller uses a stationary target. The adapter follows
that behavior and sends zero target velocity and feed-forward torque. The optional velocity,
acceleration, and torque limit fields of `JointCommand` are outside this interface. Macao
applies the summed torque limits from the robot model.
Partial commands update only the named joints. Their expiry is measured from receipt on the
local monotonic clock. If feedback is unusable, the adapter discards the sample, releases
previously commanded motors, and continues acknowledging frames. A rejected connection or
server response timeout stops the node with a diagnostic. A sustained run of unusable
feedback also stops the node once `socket_timeout` elapses.

The [PiPlus mapping](bitbots_mujoco_sim/rcssservermj_piplus.py) names each server sensor,
actuator, and sign in the native joint convention. The server model has an extra waist
actuator. The adapter holds it neutral while active position targets are present.
The `waist_kp` and `waist_kd` ROS parameters are simulation gains. The node source
declares these and the `command_timeout`, `socket_timeout`, and `imu_frame` parameters.
Use `ros2 run bitbots_mujoco_sim rcssservermj_motion --ros-args -p name:=value` to
override node parameters that are outside the launch file.

The integrated launch covers single-robot motion. Match referee state, camera frames,
and multi-robot bringup require their own integration.

## Where to make a change

- [ROS node](bitbots_mujoco_sim/rcssservermj_node.py) owns the launch parameters, ROS topics, and connection lifecycle.
- [Policy launch](launch/rcssservermj_policy.launch.py) brings up the adapter and the existing motion nodes together.
- [PiPlus mapping](bitbots_mujoco_sim/rcssservermj_piplus.py) owns joint names, directions, unit conversions, and target expiry.
- [Wire protocol](bitbots_mujoco_sim/rcssservermj_protocol.py) owns TCP framing and parsing of simulation feedback.

## Focused tests

```sh
pixi run -e default pytest \
  src/bitbots_simulation/bitbots_mujoco_sim/test/test_rcssservermj_motion.py \
  src/bitbots_motion/bitbots_rl_motion/test/test_command_handler.py
```
