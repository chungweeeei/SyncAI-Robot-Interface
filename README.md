# syncai_common

The stack's shared ROS 2 interface definitions — 16 messages, 24 services, 6
actions. No code, no nodes: `rosidl_generate_interfaces` only.

An interface lives here only when two or more packages share it; single-package
interfaces stay in their package.

```
syncai_driver_manager ──IMUState / MotorStates──►  (telemetry consumers)
        ▲  SetMotionKey / SetPolicyMode / SetSpeedScale       │ MotorStates
        │                                                     ▼
syncai_backend ─────────┼──────────► syncai_robot_state ──RobotState──► syncai_backend
        │  ScanWifiNetworks / ConnectWifiNetwork              ▲
        ▼                                                     │ WifiStatus
syncai_sys_manager ───────────────────────────────────────────┘

syncai_backend ──StartMapping / ResumeMapping / SaveMaps / ResetMapping──► syncai_mapping (pgo_node) ──ResetLIO──► syncai_pointlio
syncai_backend ◄──MappingStatus──────────────────────────── syncai_mapping (pgo_node)
syncai_backend ──Relocalize / IsValid / AutoLocalize / ResetOdometry──► syncai_localizer (localizer_node) ──ResetLIO──► syncai_pointlio
syncai_localizer (localizer_node) ──LocalizationStatus──► syncai_robot_state   (facts only: converged? which estimate?)
syncai_driver_manager ──DriverStatus──► syncai_robot_state                    (facts only: e-stop? which fault codes?)
syncai_backend ──BeginTask / EndTask / SetRobotState──► syncai_robot_state     (the robot's state machine, and the judge of a task's start)
syncai_backend ──NavigateToGoal────────────► syncai_task_runner   (the MOVE step, once it migrates off nav2_msgs/NavigateToPose;
                                                                   a CHARGE step is the same action with behavior_tree = charge.xml)
syncai_backend ──NavigateThroughGoals───────► syncai_task_runner   (the PATROL step, once it migrates off nav2_msgs/NavigateThroughPoses)
syncai_task_runner ──ComputePathToPose / ComputePathThroughPoses──► syncai_global_planner (planner_server; from the BT's planner nodes)
syncai_task_runner ──TrackPose──────────────► syncai_controller (controller_server; the charge tree's last metre, following a pose stream)
syncai_task_runner ──SetMotionKey───────────► syncai_driver_manager (the charge tree's gait switch)
syncai_task_runner ──DetectLandmark─────────► syncai_landmark_detection (landmark_detector; from the charge tree's DetectLandmark BT node)
syncai_robot_state ──FleetRobotState──► syncai_dds_bridge ──► the other robots' /robot_state (syncai_global_planner)
syncai_global_planner ──PeerIntent──► syncai_dds_bridge ──► the other robots' peer/heard (syncai_global_planner)
```

## This repository

It is its own repo so consumers import *this*, not the whole workspace. It
depends only on `ament_cmake`, `rosidl_default_generators`,
`builtin_interfaces`, `geometry_msgs` and (since 2026-11, for the planner
actions' `nav_msgs/Path`) `nav_msgs` — no first-party package. Keep it that
way: an interface package that depends on its consumers is no longer an
interface.

Consumers pull it in with vcstool:

```bash
vcs import < interface.repos          # -> src/syncai_common
colcon build --packages-select syncai_common
```

Consumers: `syncai_backend`, `syncai_robot_state`, `syncai_sys_manager`,
`syncai_driver_manager`, `syncai_pointlio`, `syncai_mapping`,
`syncai_localizer`, `syncai_task_runner` and, since 2026-10,
`syncai_controller` (served `DockToPose` until 2026-11-12; serves
`TrackPose` since 2026-11) and `syncai_behavior_tree` (the `SetMotionKey`
client node, and since 2026-11 the
`ComputePathToPose` / `ComputePathThroughPoses` ones), and since 2026-11
`syncai_global_planner` (serves both planner actions). Any change here is an ABI break
for all of them — see **Gotchas**.

## Messages

### Robot state aggregate

`RobotState` is published by `syncai_robot_state` on the relative topic
`robot_state` (BEST_EFFORT, KeepLast(1)) at 1 Hz as shipped (`publish_rate` in
`syncai_robot_state/params/robot_state_params.yaml`; code default 10 Hz).
`syncai_backend` re-serialises **a subset** of it for
`GET /api/v1/robot/state`.

```
RobotState
├─ uint64 timestamp                 SECONDS (whole seconds — see the gotcha)
├─ string robot_id, map
├─ uint8  mode                    ← constants from RobotMode
├─ uint8  state                   ← constants from RobotStatus
├─ RobotLocalizationStatus localization_status
│    ├─ RobotPose position        (x, y, z, yaw — yaw in RADIANS)
│    └─ float64 velocity          (forward linear speed from odom)
├─ RobotNetworkStatus network_status
│    └─ string wifi_info          ← a JSON object, see below
├─ RobotBatteryStatus battery_status
│    └─ float64 battery_percentage
├─ bool          localization_valid   false ⇒ localization_status is ZEROED (TF presence, nothing more)
├─ MotorStates   motor_status         the whole motor_states message (timestamp rescaled)
│    ├─ uint64        timestamp       SECONDS here (the topic carries NANOSECONDS)
│    └─ MotorState[]  states          per-joint temperature / tau_est / error
├─ RobotLowLevelMode low_level_mode   the GAIT CONTROLLER's state machine — not `mode` above
│    ├─ int32  policy_state           0 PPO / 1 HIMLOCO / 2 CHAMP / 3 ISSAC (no sentinel)
│    ├─ int32  motion_state           0 Stand / 1 Locomotion / 2 LieDown / 3 Damping /
│    │                                4 ESTOP / 5 MPC (read off the robot) / 8 UNKNOWN
│    └─ bool   safety_state           driver_manager's safety lock engaged (OURS, not the controller's)
├─ bool   localization_converged      the localizer's last guess landed: the position CAN be confirmed
└─ string state_message               one sentence for an operator: why this state
```

`localization_valid` and `motor_status` **must not reach the REST payload**
(`low_level_mode`, `localization_converged` and `state_message` are exposed
deliberately). That payload is a frozen
third-party contract whose fields the router names one by one. Adding a field
here must not add one there.

`RobotState` stays on a per-robot relative topic: one DDS domain hosts several
robots, so a shared absolute `/robot_state` would interleave them.

`FleetRobotState` (2026-12) is the part of it the other robots get, without
motors, wifi or the gait controller: `syncai_robot_state` publishes it on
`fleet/robot_state`, `syncai_dds_bridge` sends it to the fleet's domain as
`/robot_state`, and on every other robot it comes out on the absolute
`/robot_state`, which holds the **other** robots' only. `PeerIntent` is where
a robot with a route is going, from Octo3D's `peer/intent` to the others'
`peer/heard`. Both put `version` first: Humble has no type hash, so a robot
built on another layout reads garbage, and the fleet is upgraded together.

| Message | Fields | Notes |
|---|---|---|
| `RobotPose` | `x`, `y`, `z`, `yaw` | Plain floats, **not** `geometry_msgs/Pose`. `yaw` in radians; REST converts to degrees. |
| `RobotLocalizationStatus` | `position`, `velocity` | |
| `RobotNetworkStatus` | `wifi_info` | A JSON string — see below |
| `RobotBatteryStatus` | `battery_percentage` | 0–100, scaled from `sensor_msgs/BatteryState.percentage` |
| `RobotMode` | `MAINTENANCE=0`, `MANUAL=1`, `AUTO=2`, `CALIBRATION=3` | **Constants only**, names the values of `RobotState.mode`. `CALIBRATION` (2026-10) is the lidar-camera calibration session; a consumer that maps the values to names must not assume there are three. |
| `RobotStatus` | `UNINITIALIZED=0`, `IDLE=1`, `RUNNING=2`, `WARNING=3`, `ERROR=4`, `CHARGING=5` | Constants only, for `state`. `0` is `UNINITIALIZED` so a default-constructed message does not claim `IDLE`. Since 2026-11 a state machine `syncai_robot_state` owns — see "The robot's state machine". |
| `RobotLowLevelMode` | `policy_state`, `motion_state`, `safety_state` | The gait controller's state machine, from the `mode` topic. Both indices are the **controller's** vocabularies and carry **no constants** (see `SetPolicyMode`). No freshness field: `0 / 0` before the first sample looks like a real `PPO / Stand`. `safety_state` is instead `syncai_driver_manager`'s own lock (latched `safety_locked` topic). Nothing triggers that lock outside tests yet, so `false` is not a checked safety signal. |

`mode` is the live byobu session. `syncai_robot_state` polls
`syncai_sys_manager`'s `get_mode` at 1 Hz (`mode_poll_rate`, one request in
flight) because sys_manager publishes no mode topic. It reads `AUTO` until the
first answer, so a mapping session shows `AUTO` for up to one poll before
`MANUAL`. The REST layer exposes it.

`state` is the rollup of a state machine `syncai_robot_state` owns (2026-11),
most severe first: `ERROR` > `UNINITIALIZED` > `RUNNING` > `CHARGING` >
`WARNING` > `IDLE`. REST exposes it by name.

#### The robot's state machine

```
boot ──► UNINITIALIZED ──SetRobotState(IDLE)──► IDLE
IDLE ──BeginTask accepted──► RUNNING ──EndTask(COMPLETED / CANCELED)──► IDLE
RUNNING ──EndTask(FAILED)──► ERROR ──SetRobotState──► IDLE or UNINITIALIZED
IDLE ──map switch / new guess / SetRobotState(UNINITIALIZED)──► UNINITIALIZED
```

- `UNINITIALIZED` — **no operator has confirmed the robot's position.** The
  robot boots here and returns here by itself when the estimate changes under
  a confirmation (`LocalizationStatus.pose_epoch`: a map load, a new guess).
  Nothing the stack does by itself leaves it — a boot guess that converges
  does not. A task with a MOVE / PATROL / CHARGE step is refused; one without
  is still accepted. Until 2026-11 it meant only "the `map → base_link` TF has
  never been seen", which is over within seconds of boot and never true after
  a map switch; that reading survives as `localization_valid`.
- `RUNNING` — a task `BeginTask` accepted and `EndTask` has not closed. One at
  a time.
- `ERROR` — **latched**, with two causes: a task ended `FAILED`, or the robot's
  own controller reported an emergency stop or a `PROTECTION` fault
  (`DriverStatus`). Every task is refused until an operator's `SetRobotState`,
  which is itself refused `FAULT_ACTIVE` while the controller still reports
  the fault. `state_message` says what failed, a controller fault with its
  code.
- `CHARGING` — the charger delivers more than the robot draws
  (`RobotStatus.msg`). Display only.
- `WARNING` — battery below 20%, with hysteresis (clears above 25%). Display
  only.
- `IDLE` — otherwise: confirmed, nothing running.

A state that is neither `ERROR` nor `UNINITIALIZED` therefore says the position
is confirmed; there is no separate field for it. The price: a posture task run
on an unconfirmed robot reads `UNINITIALIZED` while it runs.

### LocalizationStatus

`localizer_node`'s facts about its own estimate, on the relative topic
`localization_status` (`<robot_id>/localization_status`, bare namespace),
**RELIABLE + TRANSIENT_LOCAL depth 1**, sent on every change. Its one consumer
is `syncai_robot_state`.

```
builtin_interfaces/Time stamp
string map          # the loaded map's directory name; "" with no map
bool   converged    # what relocalize_check answers: the last guess landed
uint64 pose_epoch   # changes on a map load and on every guess queued; compare for equality only
```

The localizer judges nothing and holds no "confirmed" flag: a confirmation is
`syncai_robot_state` remembering the `pose_epoch` it was given at, so any
change of the estimate withdraws it without an event to miss. The epoch is
seeded from the wall clock at start-up — a counter from zero reaches the same
value on every boot, and a confirmation would survive a restarted localizer.

### DriverStatus

What the robot's own controller says about itself, from
`syncai_driver_manager` on the relative topic `driver_status`
(`<robot_id>/driver_status`), **RELIABLE + TRANSIENT_LOCAL depth 1**, sent on
a change only. Its one consumer is `syncai_robot_state`. Lynx M20 only today.

```
builtin_interfaces/Time stamp
bool   link_alive          # the controller's reports are arriving
int32  motion_state        # the controller's own number ...
string motion_state_name   # ... and its name
bool   soft_estop
bool   hard_estop
DriverFault[] faults       # code, component, severity (WARNING / PROTECTION), name
```

`driver_manager` judges nothing: `syncai_robot_state` latches `ERROR` on an
emergency stop or a `PROTECTION` fault. An M20's soft emergency stop lasts 3 s
before the robot goes idle by itself, which is why the reader latches it.

### Wifi

| Message | Fields | Used by |
|---|---|---|
| `WifiNetwork` | `bssid`, `ssid`, `rssi` | A scan result, returned by `ScanWifiNetworks`. |
| `WifiConnection` | `uuid`, `name`, `ssid`, `active`, `int64 last_used` | A saved WiFi network, returned by `ListWifiConnections`. `last_used` is unix seconds, 0 for never. |
| `WifiStatus` | `bssid`, `ssid`, `rssi`, `ip_address`, `mac_address` | Published at 1 Hz on `wifi_status` by `syncai_sys_manager`; consumed by `syncai_robot_state`. |

`rssi` is `int8` dBm (roughly −100…0).

### Driver telemetry

Published by `syncai_driver_manager` from the gait controller's UDP telemetry.

| Message | Topic | Fields |
|---|---|---|
| `IMUState` | `imu` (SensorDataQoS) | `timestamp`, `quaternion[4]`, `gyroscope[3]`, `accelerometer[3]`, `rpy[3]`, `temperature` |
| `MotorStates` | `motor_states` (SensorDataQoS) | `timestamp` (**nanoseconds here**) + `MotorState[] states`. Also nested as `RobotState.motor_status`, where `timestamp` is **seconds** |
| `MotorState` | — | `name`, `q`, `dq`, `ddq`, `tau_est`, `temperature`, `error` |

Custom rather than `sensor_msgs/Imu` / `JointState` because they carry
per-motor `temperature` and `error`, and `IMUState` mirrors the controller's
layout.

### MappingStatus

`pgo_node`'s run state on the relative topic `mapping_status`
(`<robot_id>/pgo/mapping_status`), **RELIABLE + TRANSIENT_LOCAL depth 1** so a
reconnecting backend gets the state at once. Sent on every transition and at
1 Hz. Consumed by `syncai_backend` for `GET /api/v1/mapping`.

```
uint8 IDLE      = 0   # no graph, intake dropped, /dev/shm empty; the session starts here
uint8 MAPPING   = 1   # keyframes accumulate; reset_mapping discards and stays here
uint8 RESETTING = 2   # transient: a start/reset is waiting on the ResetLIO round trip (seconds);
                      # a resume also on its scans and its search of the saved map (tens of seconds)
uint8 state
uint32 key_poses      # this run's keyframes plus, after a resume, the saved map's
uint32 loop_closures
builtin_interfaces/Time stamp
```

`start_mapping` / `resume_mapping`: IDLE → MAPPING. Successful `save_maps`:
MAPPING → IDLE. `reset_mapping`: MAPPING → MAPPING. `IDLE = 0` so a
default-constructed message reads as the safe state.

## Services

| Service | Request | Response | Served by |
|---|---|---|---|
| `ScanWifiNetworks` | *(empty)* | `success`, `message`, `WifiNetwork[] networks` | `syncai_sys_manager` |
| `ConnectWifiNetwork` | `ssid`, `password` | `success`, `message` | `syncai_sys_manager` |
| `ListWifiConnections` | *(empty)* | `success`, `message`, `WifiConnection[] connections` | `syncai_sys_manager` |
| `ActivateWifiConnection` | `uuid` | `success`, `message`, `ssid` | `syncai_sys_manager` |
| `DeleteWifiConnection` | `uuid` | `success`, `message` | `syncai_sys_manager` |
| `SetMotionKey` | `key` | `success`, `message` | `syncai_driver_manager` |
| `SetPolicyMode` | `uint8 mode` | `success`, `message` | `syncai_driver_manager` |
| `SetSpeedScale` | six `float64` scales | `success` | `syncai_driver_manager` |
| `SwitchMode` | `uint8 mode` | `success`, `message` | `syncai_sys_manager` |
| `GetMode` | *(empty)* | `success`, `message`, `uint8 mode`, `string session` | `syncai_sys_manager` |
| `RestartMode` | *(empty)* | `success`, `message`, `uint8 mode`, `string session` | `syncai_sys_manager` |
| `ResetLIO` | *(empty)* | `success`, `message`, `float64 last_odom_time` | `syncai_pointlio` (`pointlio_node`) |
| `SaveMaps` | `file_path`, `save_patches` | `success`, `message` | `syncai_mapping` (`pgo_node`) |
| `ResetMapping` | `reset_lio` | `success`, `message`, `float64 lio_last_odom_time`, `uint32 dropped_key_poses` | `syncai_mapping` (`pgo_node`) |
| `StartMapping` | `reset_lio` | `success`, `message`, `float64 lio_last_odom_time` | `syncai_mapping` (`pgo_node`) |
| `ResumeMapping` | `map_path`, `reset_lio`, `bool use_hint`, `x`, `y`, `z`, `yaw` (`float64`, radians) | `success`, `message`, `float64 lio_last_odom_time`, `uint32 prior_key_poses`, `uint8 method`, `aligned_x`, `aligned_y`, `aligned_z`, `aligned_yaw`, `fitness`, `overlap_ratio`, `inlier_ratio`, `xy_info_ratio`, `tilt_residual_deg` (`float64`) | `syncai_mapping` (`pgo_node`) |
| `RefineMap` | `maps_path` | `success`, `message` | `syncai_mapping` (`hba_node`) |
| `SavePoses` | `file_path` | `success`, `message` | `syncai_mapping` (`hba_node`) |
| `Relocalize` | `pcd_path`, `x`, `y`, `z`, `yaw`, `pitch`, `roll` (`float32`, radians) | `success`, `message` | `syncai_localizer` (`localizer_node`) |
| `IsValid` | `int32 code` | `bool valid` | `syncai_localizer` (`localizer_node`) |
| `AutoLocalize` | *(empty)* | `success`, `message`, `x`, `y`, `z`, `yaw`, `fitness`, `inlier_ratio` (`float32`), `int32 candidates` | `syncai_localizer` (`localizer_node`) |
| `ResetOdometry` | `bool use_hint`, `x`, `y`, `yaw` (`float32`, radians), `bool global_fallback`, `bool skip_seed` | `success`, `message`, `string method`, `x`, `y`, `yaw`, `z`, `fitness`, `inlier_ratio` (`float32`), `int32 candidates` | `syncai_localizer` (`localizer_node`) |
| `SetRobotState` | `uint8 state` (`RobotStatus.IDLE` / `UNINITIALIZED`) | `success`, `uint8 code`, `message`, `uint8 state` | `syncai_robot_state` |
| `BeginTask` | `task_id`, `bool needs_localization` | `bool accepted`, `uint8 code`, `message` | `syncai_robot_state` |
| `EndTask` | `task_id`, `uint8 outcome`, `reason` | `success`, `message` | `syncai_robot_state` |
| `DetectLandmark` | `landmark_id`, `target_frame`, `float32 max_age` | `error_code` (`uint16`), `error_msg`, `geometry_msgs/PoseStamped pose`, `float32 age`, `uint16 consecutive`, `bool ambiguous`, `float32 reprojection_error_px` | `syncai_landmark_detection` (`landmark_detector`) |

Notes:

- **`BeginTask` is a decision, `EndTask` its other half** (2026-11). The
  backend asks `begin_task` as the first activity of every task run — a run a
  schedule started included, which no REST check sees — and an accepted task
  is `RUNNING` from that call on. Refusals: `ERROR_LATCHED` (every task),
  `NOT_INITIALIZED` (`needs_localization` on an unconfirmed robot), `BUSY`
  (another `task_id`). A refused run fails at once and sends no `end_task`; an
  accepted one sends exactly one. Idempotent per `task_id`, so a retried call
  cannot read `BUSY` against itself. `EndTask.outcome` has no zero value on
  purpose.
- **`SetRobotState` is the operator's switch**, the only way into `IDLE` from
  `UNINITIALIZED` and the only way out of `ERROR`. `IDLE` is refused
  `NOT_CONVERGED` while the localizer's last guess has not landed. It is
  **not** refused while a task runs — it is also the recovery for a task
  whose `end_task` never comes — so the backend refuses it for a running job.
- **`SetMotionKey.key` is a string**, forwarded verbatim to the gait
  controller: `0` stand, `1` locomotion, `2` lie down, `3` damping, `4`
  emergency stop, `5` MPC. Backend callers: the `STANDUP` / `LIEDOWN` task
  steps (`syncai_backend/temporal/activities.py`) and
  `POST /api/v1/robot/set_motion_key`. That endpoint **does not forward `"4"`**
  (answers 200 with `sent: false`): an e-stop over unauthenticated HTTP on an
  unacknowledged one-way link is not a safety guarantee.
- **`SetSpeedScale` has six scales** (`fwd`, `back`, `left`, `right`,
  `turn_l`, `turn_r`) because the controller tracks velocity asymmetrically;
  the driver manager applies them to `cmd_vel`. Its response has no `message`.
- **`SetPolicyMode.mode` is a bare `uint8`**, the controller's policy index —
  not `RobotMode`. `POST /api/v1/robot/set_policy_mode` accepts only `0` (PPO)
  and `1` (HIMLOCO); non-REST callers can still send `2` (CHAMP) or `3`
  (ISSAC). The vocabulary is documented only in `msg/RobotLowLevelMode.msg`,
  which explains why neither place declares constants.
- **`ResetLIO` and `ResetMapping` are one contract.** The backend calls
  `reset_mapping` on `pgo_node`, which pauses intake, calls `ResetLIO` on
  `pointlio_node`, rebuilds its graph and resumes, dropping every cloud/odom
  pair at or before the returned `last_odom_time`. `ResetLIO`'s request is
  empty on purpose (a reset is not a reconfigure); `reset_lio: false` resets
  the graph alone, for bag replay. The `.srv` comments are the design record.
  **The robot must be standing still** during a reset — the LIO re-runs a
  static IMU init, and nothing enforces it.
- **`StartMapping` is the same sequence from IDLE.** pgo starts idle and banks
  nothing until `start_mapping` (refused while MAPPING, as `reset_mapping` is
  refused while IDLE). A successful `SaveMaps` returns pgo to IDLE, frees its
  keyframes and clears `/dev/shm`, so a run is `start_mapping … save_maps`.
  The stillness rule applies here too.
- **`ResumeMapping` begins a run on top of a saved map** (2026-11): pgo loads
  the map's `poses.txt` + `patches/`, resets the LIO, finds the robot in the
  saved map (near the request's hint; else near the pose the nav session's
  localizer last saved on that map, `method` `METHOD_LAST_POSE`; else by
  searching it) and maps on in that map's frame with the saved keyframes
  frozen. IDLE only, and it **blocks for
  tens of seconds** (the load, the reset, the scans, the search): size the
  timeout for 60 s. The run is then saved with `SaveMaps` into **another**
  directory; a save into `map_path` is refused. The stillness rule applies.
- **`SaveMaps` writes the layout the map catalogue depends on** (`map.pcd`,
  `patches/<i>.pcd`, `poses.txt` with bare basenames, and for a resumed run
  `sessions.json`, where each mapping run begins in `poses.txt`); the `.srv`
  documents it.
- **`RefineMap` / `SavePoses` are offline mapping** (`hba_node`): load the
  `patches/` + `poses.txt` from a `SaveMaps` with `save_patches: true`, refine
  the poses, write them to a separate file. Nothing in a session or the
  backend calls them.
- **`Relocalize` success is a receipt; `IsValid` is the result.** Registration
  runs async; `IsValid` with `code: 0` reports whether the first registration
  after the guess converged (`code: 1` always returns `valid: true`, a liveness
  probe). The backend follows `Relocalize` with an `initialpose` publish — the
  tilted lidar mount means a flat guess never converges. Both are under the
  bare robot_id namespace (`<robot_id>/relocalize`).
- **`AutoLocalize` success is a result, not a receipt** — the opposite of
  `Relocalize`. The kidnap recovery: no hint, a global search over the map's
  `poses.txt` keyframes × a yaw sweep, then a wait until the localizer's timer
  has registered against the pose found. Blocks up to the node's two deadlines
  (15 s by default), fails rather than guesses on an ambiguous match, and on
  any failure leaves localization as it was. Needs a map saved with
  `save_patches`. The backend called it behind `POST /api/v1/localization/auto`
  until 2026-10-15; that route now calls `ResetOdometry` with `skip_seed`,
  which ends in the same search on scans of a freshly reset Point-LIO.
- **`ResetOdometry` is `ResetLIO` for the nav session** — zero the odometry
  the way a wheeled robot resets its encoders, without losing the map pose.
  A bare `ResetLIO` there leaves the localizer's map → odom correction solved
  against the old origin, so it never re-converges; `localizer_node` owns the
  sequence instead: `ResetLIO`, drop everything at or before its
  `last_odom_time`, seed the new run from the hint or the last trusted
  registration, wait for its own registration, and optionally fall back to
  `AutoLocalize`'s search. `skip_seed` tries no seed and goes straight to
  that search — the kidnap case, where the last trusted registration is wrong
  by definition or, right after boot, missing. A result, not a receipt;
  blocks up to its deadlines' sum (17 s, 32 s with the fallback, 27 s with
  `skip_seed`, by default). **The robot must be standing still**, as for
  every LIO reset. The backend calls it with `skip_seed` behind
  `POST /api/v1/localization/auto` (2026-10-15), with a 40 s client timeout.
- **`RestartMode` restarts the live mode's session.** `SwitchMode` to the live
  mode is a no-op, so this is the only way to restart a wedged stack. Refused
  with no session up, with both sessions up, and **always** in MANUAL
  (`pgo_node` may hold an unsaved map) — so in practice it restarts AUTO or
  MAINTENANCE. The backend
  does not call it yet.

Convention: callers check `success` and surface `message` verbatim (e.g. a
failed wifi connect becomes HTTP 400 with that string).

## Actions

### NavigateToGoal

`nav2_msgs/NavigateToPose` plus a failure reason.

- **Goal:** `pose` (`PoseStamped`, in `map`), `behavior_tree` (absolute XML
  path, or since 2026-10 a bare file name resolved against task_runner's
  `behavior_trees/`; empty = default `move.xml`. `dock.xml` / `undock.xml`,
  the docking trees, went on 2026-11-12 with `DockToPose`: a goal naming one
  is rejected before the tree runs).
- **Result:** `error_code`, `error_msg`.
- **Feedback:** nav2's `current_pose`, `navigation_time`,
  `estimated_time_remaining`, `number_of_recoveries`, `distance_remaining`,
  plus `number_of_replans` (plans after the first, i.e. detours) and
  `status_msg` (a free-text English sentence for the operator console, e.g.
  "Following the path" — never switch on it).

Served by `syncai_task_runner` on `navigate_to_goal`
(`<robot_id>/navigate_to_goal`), alongside the **unchanged**
`nav2_msgs/NavigateToPose` on `navigate_to_pose` — same navigator, tree and
preemption rules. It exists so the backend's MOVE step can tell the operator
whether the robot failed to plan or to drive. The backend still uses the nav2
action; that one is removed after the backend migrates.

| `error_code` | Meaning |
|---|---|
| `NONE` = 0 | Also carried by `SUCCEEDED` and `CANCELED`. **`ABORTED` + `NONE` is not a navigation failure**: the goal was preempted by a newer one, or rejected before the tree ran (other navigator busy, or `behavior_tree` failed to load) |
| `UNKNOWN` = 1 | The tree failed with no node reporting: an exception, or a server that never acknowledged the goal (`error_msg` names it). 1–99 is the navigator / tree range |
| `FOLLOW_PATH_FAILED` = 100 | Path following failed after retries: blocked with no detour, no progress, or robot pose lost. 1xx is the controller range |
| `PLAN_FAILED` = 200 | Planning failed twice (after a dynamic-overlay clear) with no finer reason. 2xx is the planner range |
| 201–224 | The planner's own reason (2026-11), copied unchanged from `ComputePathToPose`'s result — see **Planning failure codes** |
| `DOCK_FAILED` = 300 | The docking branch failed: the last metre onto a charger (`TrackPose`, its reason in `error_msg`) or the gait switch around it. Such a goal can still carry 100 / 200: that is its staging leg, i.e. the charger was unreachable. 3xx is the docking range (until 2026-11-12 also `dock.xml` / `undock.xml`'s, through `DockToPose`) |

Ranges follow nav2 Iron's, so a finer code is `base + n`: the planner's
reasons are since 2026-11, the controller's still to come (Humble's
`FollowPath` result carries none). Clients may switch on the hundreds; the
three bases are never renumbered. Field names mirror nav2's
because one navigator template in `syncai_task_runner` serves both actions.

### NavigateThroughGoals

`nav2_msgs/NavigateThroughPoses` plus `NavigateToGoal`'s failure reason and
feedback (2026-11): the patrol route.

- **Goal:** `poses` (`PoseStamped[]`, in `map`; each z picks its floor),
  `behavior_tree` (empty = `patrol.xml`).
- **Result:** `error_code`, `error_msg` — `NavigateToGoal`'s table, the same
  numbers; a waypoint's planning reason is the goal's, and `error_msg` names
  the leg.
- **Feedback:** nav2's six fields (`number_of_poses_remaining` included) plus
  `number_of_replans` and `status_msg`.

Served by `syncai_task_runner` on `navigate_through_goals` beside the
**unchanged** `nav2_msgs/NavigateThroughPoses` on `navigate_through_poses`,
which stays until the backend's PATROL step has migrated.

### ComputePathToPose / ComputePathThroughPoses

`nav2_msgs`' two planner actions, goal field for field, with `error_code` /
`error_msg` added to the result (2026-11) — what nav2 Iron added to its own.
Served by `syncai_global_planner`'s `planner_server` on
`compute_path_to_pose` / `compute_path_through_poses` **in place of** the nav2
types: their only clients are the BT nodes of the same names, so there was no
old shape to keep. The backend does not call them; it reads their codes
through `NavigateToGoal` / `NavigateThroughGoals`, which copy them unchanged.

#### Planning failure codes

One table in four files — the two planner actions and the two navigation
results. Where nav2 Iron / Jazzy has the reason, the number and name are
theirs; 220 and up are this stack's own. **Retry** is whether the same goal
sent again later can succeed — what a client deciding on a retry needs.

| `error_code` | Meaning | Retry |
|---|---|---|
| `PLAN_FAILED` = 200 | No finer reason: a planner that gave none, or threw | may help |
| `INVALID_PLANNER` = 201 | `planner_id` names no loaded planner | no |
| `TF_ERROR` = 202 | Start or goal not transformable into `map`, or no robot pose | may help |
| `START_OUTSIDE_MAP` = 203 / `GOAL_OUTSIDE_MAP` = 204 | Outside the map's grid | no |
| `START_OCCUPIED` = 205 / `GOAL_OCCUPIED` = 206 | No surface the robot can stand on near it — a wall, a ledge, the wrong floor, or a person (`error_msg` says which) | may help |
| `TIMEOUT` = 207 | The search ran out of time or iterations | may help |
| `NO_VALID_PATH` = 208 | Every reachable cell searched: the way is closed by a person (may clear) or a keepout zone (will not) | may help |
| `NO_VIAPOINTS_GIVEN` = 209 | A route with no waypoints | no |
| `MAP_NOT_LOADED` = 220 | No 3D map loaded | no (until a map switch) |
| `MAP_LOADING` = 221 | The surface map is still being built | yes |
| `START_IN_KEEPOUT` = 222 | The robot stands inside a keepout zone | no (until moved) |
| `GOAL_IN_KEEPOUT` = 223 | The goal, or a waypoint, lies inside a keepout zone | no (until the zone is edited) |
| `DISCONNECTED` = 224 | Start and goal on ground no stair joins | no |

### DockToPose (removed 2026-11-12)

The last metre onto (or off) a dock, a pose-to-pose approach served by
`controller_server` on `dock_to_pose` for `dock.xml` / `undock.xml` (2026-10).
It went with those trees and the `DockingController`; a charge's last metre is
`TrackPose`. Its codes 301–305 (`TRANSFORM_FAILED`, `CONTROLLER_BUSY`,
`FAILED_TO_CONTROL`, `TIMEOUT`, `INVALID_PLUGIN`) stay retired inside the 300
range — never reuse them, since logs and bags from before still carry them.

### TrackPose

Drive `base_link` to a pose that keeps moving: a pose stream (`pose_topic`,
`geometry_msgs/PoseStamped`) or a TF frame (`tracked_frame`) followed for the
whole goal, plus a fixed `target_offset`. Served by `controller_server` on
`track_pose` (`<robot_id>/track_pose`) beside `follow_path`, one of the two
at a time (`dock_to_pose` was the third until 2026-11-12). Added 2026-11 for the last metre
of a charge, where a node of the charge tree polls `DetectLandmark` and
publishes the sightings it trusts on the topic followed (the detector itself
publishes nothing); the action knows nothing of landmarks. Modelled on nav2's `FollowObject`
(field names kept) but it **succeeds once the goal checker accepts the pose**,
takes the offset and `controller_id` / `goal_checker_id` per goal, and uses
3xx codes. Not `DockToPose` re-sent (when it existed): that one treated a moved target as a
hazard (each preempt restarted its timeout and re-checked the start gate) and
took a planar, unstamped goal.

- **Goal:** `pose_topic` or `tracked_frame` (exactly one); `target_offset`
  (`base_link`'s pose at the end, in the tracked pose's frame — a tag docked
  0.33 m in front: `x: 0.33`, yaw π); `controller_id`, `goal_checker_id`
  (empty → the server's track defaults); `pose_timeout` (stop and wait),
  `lost_timeout` (abort), `max_duration` (never restarted by an update) —
  `Duration`s, zero → server defaults; `target_filter_window` (2026-11:
  seconds of targets in odom the server takes the **median** of, for a tracked
  thing that stands still; 0 → no filter). Each pose is transformed into odom
  **at its own stamp** and projected onto the floor. A publisher unsure of a
  pose does not publish it; the server takes every message as a sighting.
- **Result:** `error_code`, `error_msg`, `total_elapsed_time`,
  `final_distance_error` / `final_lateral_error` / `final_yaw_error`.
- **Feedback:** `state` (`WAITING_FOR_POSE` / `TRACKING` / `HOLDING`),
  `distance_to_target`, `lateral_error`, `yaw_error`, `pose_age`,
  `poses_received`, `tracking_time`, `poses_rejected`, once per control cycle.

The target lives in odom, so the odometry only has to hold from one pose to
the next. What a failing odometry does is guarded (2026-11): a pose the
odometry has not reached yet is waited for, then dropped and counted in
`poses_rejected` — never the end of the goal by itself; with a filter window,
targets that scatter in odom stop the robot (`HOLDING`) and end the goal
`TARGET_UNSTABLE` if they do not settle. Inside the goal checker's tolerances
the target is frozen until the robot leaves them, and `pose_timeout` does not
apply.

| `error_code` | Meaning |
|---|---|
| `NONE` = 0 | Also `SUCCEEDED` and `CANCELED`; `ABORTED` + `NONE` is "superseded or not started" |
| `UNKNOWN` = 1 | |
| `INVALID_GOAL` = 331 | Both or neither of `pose_topic` / `tracked_frame`, or a `target_offset` that is not a rotation |
| `TRANSFORM_FAILED` = 332 | Poses came and none was transformable into odom at its stamp for `lost_timeout` (one such pose is only dropped) |
| `LOST` = 333 | No pose for `lost_timeout` |
| `FAILED_TO_CONTROL` = 334 | The controller threw, the robot pose was lost past `failure_tolerance`, the odometry moved faster than anything commanded, or the robot stood too far from the first target. No progress checker runs |
| `TIMEOUT` = 335 | `max_duration` elapsed before the goal checker accepted the pose |
| `CONTROLLER_BUSY` = 336 | `follow_path` was driving (or, until 2026-11-12, `dock_to_pose`) |
| `INVALID_PLUGIN` = 337 | `controller_id` / `goal_checker_id` is not loaded |
| `TARGET_UNSTABLE` = 338 | With `target_filter_window`: the window's targets scattered past the server's limits for `lost_timeout` — the tracked thing moved, the odometry diverged or was reset, or the publisher alternates between two poses |

### ExecuteTask

Goal `uuid` / `timestamp` / `behavior_tree` (an **inline BT XML string**),
result `success` / `message` / `finished_timestamp`, feedback `status` /
`elapsed_ms`.

**Nothing implements or calls it.** The backend's `RobotWorkflow` sequences
steps itself (`MOVE` → nav2, `ARTIFACT` → artifact REST API). It is kept in
case tick-level parallelism ever needs a whole tree on the robot.

## Depending on this package

C++ (`CMakeLists.txt` + `package.xml`):

```cmake
find_package(syncai_common REQUIRED)
ament_target_dependencies(${target} syncai_common)   # or list it in `set(dependencies …)`
```

```xml
<depend>syncai_common</depend>
```

```cpp
#include "syncai_common/msg/robot_state.hpp"
#include "syncai_common/srv/set_motion_key.hpp"
```

Python (once the workspace is sourced):

```python
from syncai_common.msg import RobotState, RobotMode
from syncai_common.srv import ScanWifiNetworks, ConnectWifiNetwork, SetMotionKey
from syncai_common.action import NavigateToGoal
```

Use constant-only messages as class attributes:

```python
if state.mode == RobotMode.AUTO: ...
```

## Build

```bash
colcon build --packages-select syncai_common
source install/setup.bash
```

Then rebuild every dependent package — generated code does not update in
place, and `--symlink-install` does not help:

```bash
colcon build --packages-up-to syncai_robot_state syncai_driver_manager
```

Inspect the generated interfaces:

```bash
ros2 interface show syncai_common/msg/RobotState
ros2 interface list | grep syncai_common
```

## Gotchas

- **Changing a field is an ABI break.** Rebuild *and restart* every node using
  the message; a mismatch fails at the type-hash level with no useful error. On
  a live robot, rebuild the whole workspace.
- **Renumbering a constant is a silent ABI break.** Constants compile into
  consumers, so nothing fails loudly — but old bags decode to the wrong names
  (as happened when `RobotStatus` gained `UNINITIALIZED = 0`).
  `NavigateToGoal`'s `100` / `200` / `300` bases are fixed because the backend
  switches on them, and the 3xx reasons (`TrackPose`'s 331–338; the retired
  `DockToPose`'s 301–305, never to be reused) sit inside the 300 range for
  the same reason. The planning codes 200–224 are written out in **four**
  files (`ComputePathToPose`, `ComputePathThroughPoses`, `NavigateToGoal`,
  `NavigateThroughGoals`; an interface cannot import another's constants):
  change one, change all four.
- **Timestamp units differ.** `ExecuteTask`: milliseconds.
  `RobotState.timestamp` and `motor_status.timestamp`: **seconds** (the
  frontend multiplies by 1000). The `motor_states` topic: **nanoseconds**
  (the telemetry WebSocket needs sub-second ordering at 20 Hz). Each `.msg`
  states its unit — check before mixing.
- **`RobotState.timestamp` cannot order samples.** Whole seconds repeat at
  10 Hz, and jitter can repeat them at 1 Hz. Use it for display; subscribe
  `motor_states` for sub-second resolution.
- **No message has a `std_msgs/Header`** and none has a `frame_id`; timestamps
  are bare `uint64` (except `MappingStatus.stamp`, a
  `builtin_interfaces/Time`). Anything needing TF uses a `geometry_msgs` type,
  as `NavigateToGoal` does. `RobotLowLevelMode` has no timestamp at all — its
  upstream source carries no clock.
- **Constant-only messages (`RobotMode`, `RobotStatus`) are publishable types
  with zero fields.** Publishing one is legal and meaningless.
- **Every new interface must be listed in `CMakeLists.txt`** — the directories
  are not globbed. (The `.gitkeep` files in `msg/`, `srv/`, `action/` are
  harmless leftovers.)
