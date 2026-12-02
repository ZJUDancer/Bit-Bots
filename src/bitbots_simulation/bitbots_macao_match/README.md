# Macau match composition

This package adapts server GS observations to the existing GameState interface.
It subscribes to the shared client's raw perceptions, never to another TCP connection.
The watchdog uses wall time and asserts the HCM stop input before the first valid
state, after malformed state, and while the server is unavailable. No synthetic
playing state or map transform is published.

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

An optional `initial_pose` is a configured placement prior in the team's field
frame. The shared client requests that placement only in server Initial; the
localization handler uses the same prior at startup. It is never updated from
server ground truth, and is not reused as a known pose after in-play removal.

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

Team communication is opt-in. Supply `team_communication` network settings in
each match configuration before enabling `--teamcom`. Loopback setups need a
unique port for every teammate; separate teams need separate port sets.

Use matching native Pi+ server and client revisions. Each robot needs a separate
ROS domain, and exactly one simulation clock per domain. GS team
names and numeric team IDs must be consistent across the match. The adapter
requires the configured own roster to be present; incomplete team information
keeps the robot stopped instead of guessing missing teammates' penalties.
