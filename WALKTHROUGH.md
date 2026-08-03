# OAK_Obstacle_PX — Walkthrough

**Goal:** Holybro X500 + Pixhawk (PX4) + Holybro Jetson baseboard + OAK-D Pro.
GPS-waypoint missions with onboard obstacle avoidance. SITL first, then hardware.

Architecture is inspired by [CERLAB-UAV-Autonomy](https://github.com/Zhefan-Xu/CERLAB-UAV-Autonomy)
(mapping → planning → offboard control), but rebuilt natively for **ROS 2 Humble +
PX4 uXRCE-DDS** (CERLAB is ROS 1 Noetic / MAVROS).

---

## 1. System overview

```
                     GPS mission YAML (missions/*.yaml)
                               │
 ┌──────────────┐     ┌────────▼─────────┐      ┌──────────────────┐
 │ OAK-D Pro    │     │   opx_control    │ DDS  │   PX4 (FMU)      │
 │ (real HW) or │     │  mission_node    │◄────►│ via MicroXRCE-   │
 │ SITL depth   │     │  offboard FSM +  │      │ Agent            │
 │ camera       │     │  path tracking   │      └──────────────────┘
 └──────┬───────┘     └───▲──────────┬───┘
        │ PointCloud2     │ path     │ goal (current segment)
 ┌──────▼───────────────┐ │          │
 │     opx_planner      │─┘          │
 │ rolling 3-D voxel    │◄───────────┘
 │ map + A* replanning  │
 └──────────────────────┘
```

| Package | Language | Role |
|---|---|---|
| `opx_control` | C++ | Offboard mission FSM: arm → takeoff → fly GPS waypoints via planner paths → land. Publishes odom/TF from PX4, converts NED↔ENU and GPS→local. |
| `opx_planner` | C++ | Rolling 3-D voxel occupancy map from depth pointcloud + 3-D A* local planner, replans at fixed rate, publishes `nav_msgs/Path`. |
| `opx_perception` | launch/config | SITL: `ros_gz_bridge` for the simulated depth camera. Real HW: `depthai_ros_driver` (v3) for OAK-D Pro pointcloud. |
| `opx_bringup` | launch/config | Top-level launch: `sitl.launch.py`, `hardware.launch.py`, RViz config, missions. |

**Frames** (REP-105): `map` (ENU, PX4 local origin) → `base_link` (from PX4 odometry)
→ `camera_link` → optical frame (static). All planning happens in `map`.
PX4 talks NED; `opx_control` owns every NED↔ENU / GPS→local conversion.

**Key ROS topics**

| Topic | Type | Producer → Consumer |
|---|---|---|
| `/opx/cloud` | `sensor_msgs/PointCloud2` | camera → planner |
| `/opx/odom` | `nav_msgs/Odometry` | control → planner/rviz |
| `/opx/goal` | `geometry_msgs/PoseStamped` | control → planner |
| `/opx/path` | `nav_msgs/Path` | planner → control |
| `/opx/map_cloud` | `sensor_msgs/PointCloud2` | planner → rviz (occupied voxels) |
| `/fmu/in/*`, `/fmu/out/*` | `px4_msgs/*` | control ↔ PX4 |

**Design choices & why**

- **uXRCE-DDS instead of MAVROS** — native PX4↔ROS2 path, lower latency, and
  `MicroXRCEAgent` was already installed. MAVROS stays available as fallback.
- **Whole mission flown in OFFBOARD** — PX4 removed the old avoidance interface for
  AUTO.MISSION, so the mission is executed as offboard setpoints: GPS waypoints are
  converted to local ENU goals, the local planner produces a collision-free path,
  and the controller tracks it with a lookahead carrot. Same concept as CERLAB.
- **No PCL dependency** — pointclouds parsed with `sensor_msgs` iterators; keeps
  Jetson builds light.
- **PX4 v1.15.4 + px4_msgs `release/1.15`** — message definitions must match the
  firmware flashed on the Pixhawk. Flash v1.15.x on the real FMU.

## 2. Host environment (already present)

- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic (`gz-sim8`), `ros_gz` bridge
- `MicroXRCEAgent` at `/usr/local/bin`
- `depthai-ros` v3 driver packages (for the real OAK-D Pro), depthai 3.7.1 python
- MAVROS (apt) as fallback / QGC-style tooling

Imported assets from earlier projects (`~/ros2_ws`): x500 Gazebo models,
`dense_forest.sdf` world, OAK-D Pro RGBD config — reused/adapted where noted below.

## 3. Repository layout

```
OAK_Obstacle_PX/
├── WALKTHROUGH.md          ← this file (kept current with every edit)
├── PX4-Autopilot/          ← v1.15.4, cloned, gitignored (SITL firmware)
├── ros2_ws/
│   └── src/
│       ├── px4_msgs/       ← release/1.15, cloned
│       ├── opx_control/
│       ├── opx_planner/
│       ├── opx_perception/
│       └── opx_bringup/
├── missions/               ← GPS waypoint YAMLs
└── scripts/                ← run_sitl.sh etc.
```

## 4. Build

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select px4_msgs   # once, ~3 min
colcon build --symlink-install --packages-skip px4_msgs
source install/setup.bash
```

PX4 SITL (once):

```bash
cd PX4-Autopilot
make px4_sitl gz_x500_depth      # x500 airframe with forward OAK-D-Lite depth cam
```

## 5. Run — SITL

```bash
# terminal 1 — PX4 SITL + Gazebo (opx_obstacles world: pillars, wall, building,
# moving box). HEADLESS=1 skips the Gazebo GUI; RESET_PARAMS=1 wipes PX4 params.
cd ~/Applications/OAK_Obstacle_PX
./scripts/run_sitl.sh

# terminal 2 — the full avoidance stack. Mission flies automatically.
source /opt/ros/humble/setup.bash
source ~/Applications/OAK_Obstacle_PX/ros2_ws/install/setup.bash
ros2 launch opx_bringup sitl.launch.py rviz:=false \
    mission:=$HOME/Applications/OAK_Obstacle_PX/missions/sitl_test.yaml

# terminal 3 — RViz (camera view, pointcloud, voxel map, path). Always use the
# helper: it sets use_sim_time (without it TF fails and displays stay EMPTY)
# and survives snap-confined shells.
./scripts/rviz.sh
```

Dense world (doorway + hall):

```bash
./scripts/run_sitl.sh opx_dense                    # terminal 1
ros2 launch opx_bringup sitl.launch.py rviz:=false \
    mission:=$HOME/Applications/OAK_Obstacle_PX/missions/sitl_dense.yaml   # terminal 2
```

### GPS mission from a QGroundControl `.plan`

The controller reads QGC `.plan` files directly (`mission_node` detects the
`.plan` extension and parses the JSON — TAKEOFF(22)/WAYPOINT(16)/LAND(21) items,
`params[4,5,6]` = lat/lon/alt, frame 3 = relative altitude). Workflow:

1. **Author the mission on a real map** in QGroundControl
   (`~/Downloads/QGroundControl.AppImage`): place takeoff, waypoints, land.
2. Save the `.plan` into `missions/` (the sample `missions/sitl_gps.plan` is a
   real one over Colombo: home 6.929431, 79.861859 → land 18 m SW).
3. **The Gazebo world's GPS origin must match the plan's home** — that is what
   makes the GPS→local conversion land the obstacles where the drone flies.
   `opx_gps.sdf` sets `spherical_coordinates` to the sample plan's home and
   places a 5-obstacle slalom + gate on the takeoff→land leg. For a *different*
   plan, copy `opx_gps.sdf`, edit `latitude_deg`/`longitude_deg` to the new
   home, and reposition obstacles (helper math in the progress-log entry below).

```bash
./scripts/run_sitl.sh opx_gps                      # terminal 1
python3 scripts/set_sitl_params.py                 # once: EKF height ref -> GPS
# (restart terminal-1 SITL after the very first param set)
ros2 launch opx_bringup sitl.launch.py rviz:=false \
    mission:=$HOME/Applications/OAK_Obstacle_PX/missions/sitl_gps.plan   # terminal 2
./scripts/rviz.sh                                  # terminal 3 (optional)
```

To watch on QGC's map while it flies: launch `QGroundControl.AppImage` — it
auto-connects to SITL on UDP 14550 and shows the live GPS position + the loaded
plan. (QGC is a *viewer/planner* here; the offboard stack does the flying.)

`sitl.launch.py` starts: MicroXRCEAgent (UDP :8888) → `/clock` + RGB-image
bridges → `gz_cloud_source` (native gz-transport depth cloud, FLU frame) →
static TFs → `opx_planner` → `opx_control` → RViz (`rviz:=false` to disable).

Notes:
- RViz must be started from a normal terminal session — launching it from a
  snap-confined shell (e.g. VSCode's integrated terminal) crashes Qt.
- If a Gazebo server is already running from another project, `run_sitl.sh`
  refuses to start (PX4 would silently attach to the wrong world) — kill it
  with `pkill -f "gz sim"` first.
- First run on a machine: `python3 scripts/set_sitl_params.py` once (with SITL
  running) to switch the EKF height reference to GPS, then restart SITL.

## 6. Run — hardware (Jetson)

*(to be finalized during the hardware phase)*

```bash
ros2 launch opx_bringup hardware.launch.py mission:=missions/field_test.yaml
```

- MicroXRCEAgent on the Pixhawk TELEM port (`serial --dev /dev/ttyTHS1 -b 921600`,
  PX4 params `UXRCE_DDS_CFG = TELEM2`, matching baud)
- OAK-D Pro via `depthai_ros_driver` producing `/opx/cloud`
- Same planner/control stack as SITL — that is the point of the split.

## 7. Safety / failsafes

- OFFBOARD is only entered after FCU heartbeat + valid local position + first path.
- Planner publishes an empty path when no collision-free route exists → controller
  **holds position** (setpoint frozen) until a path appears again.
- RC pilot can always flip the mode switch out of OFFBOARD; PX4 offboard-loss
  failsafe (`COM_OBL_RC_ACT`) should be set to *Hold* on real hardware.
- `auto_arm` param is `true` only in SITL; on hardware, arming/mode is pilot-initiated.

---

## Progress log

*Maintained as the project evolves — newest at the bottom.*

- **2026-07-22** — Repo initialized. Environment audited (ROS2 Humble, gz Harmonic,
  XRCE agent, depthai-ros v3 present; no PX4 source). Decision: rebuild CERLAB
  architecture for ROS2/uXRCE-DDS rather than port ROS1 code. Cloned
  `px4_msgs@release/1.15`; `PX4-Autopilot@v1.15.4` cloning in background.
- **2026-07-22** — Wrote the full stack: `opx_planner` (voxel hash map, inflation
  offsets, 26-connected A*, LOS shortcutting), `opx_control` (offboard FSM,
  GPS→ENU conversion, carrot tracking, full-attitude odom/TF — roll/pitch kept
  because the camera cloud is transformed through this TF), `opx_perception`
  (`cloud_relay` + SITL gz bridge + OAK-D Pro pipeline imported from
  `~/ros2_ws/src/oak_obstacle_avoidance`), `opx_bringup` (SITL/hardware launches,
  SITL+hardware param profiles, RViz config). Custom world `opx_obstacles.sdf`
  derived from PX4 `default.sdf` (same physics/sensor plugins) with pillars, an
  8 m wall, and a building along the mission legs. Sample mission
  `missions/sitl_test.yaml`: 50 m north through the course, 15 m east, return, land.
- **2026-07-22** — Builds: `px4_msgs` (8 min) + all 4 opx packages compile clean.
  PX4 gotchas hit & fixed: `pip install -r Tools/setup/requirements.txt` fails on
  modern pip (`matplotlib>=3.0.*` spec) — installed the needed subset instead:
  `kconfiglib empy==3.3.4 jinja2 pyros-genmsg packaging toml pyyaml jsonschema future`.
  (`empy` **must** be 3.3.4; 4.x breaks PX4 codegen.) Second gotcha: the shallow
  NuttX submodule has no tags, so `px_update_git_header.py` crashes with
  `IndexError` — fixed with a local-only tag matching the pinned version:
  `git -C PX4-Autopilot/platforms/nuttx/NuttX/nuttx tag nuttx-11.0.0`.
  (The `symforce` configure warning is non-fatal — EKF generated code is committed.)
- **2026-07-22 — SITL transport war story** (read this before touching the camera
  pipeline). Symptoms: mission flew but the map stayed empty — the drone flew
  blind through obstacles (ulog showed 0.01 m "clearance" through a pillar).
  Chain of causes found & fixed:
  1. **Stale Gazebo server**: PX4 attaches to ANY running gz server instead of
     starting its own world. `run_sitl.sh` now refuses to start if one exists.
  2. **`~/ardupilot_gazebo/models` on `GZ_SIM_RESOURCE_PATH` (bashrc) shadowed
     PX4's x500 models** — drone spawned without the depth camera and with a
     mismatched IMU (EKF "Attitude failure" spam). `run_sitl.sh` builds the
     resource path from scratch now.
  3. **gz-transport advertised on docker0** (172.17.0.1) — `GZ_IP=127.0.0.1`
     everywhere (script + launch).
  4. **The bridged pointcloud (~5 MB/sample) never survived the DDS hop.**
     Root causes stack: CycloneDDS picks a random interface per process on a
     multi-interface machine, and stock `net.core.rmem_max` (208 KB) cannot hold
     one fragmented cloud. Interface pinning via `CYCLONEDDS_URI`/
     `ROS_LOCALHOST_ONLY` fixed node↔node but broke discovery of the
     MicroXRCEAgent (it embeds FastDDS, not the rmw). **Final design: dropped
     `ros_gz_bridge` for the cloud entirely** — `opx_perception/gz_cloud_source`
     subscribes over native gz-transport (TCP, reliable) and decimates
     (stride 4) BEFORE publishing, so the ROS message is small and boring.
     `ros_gz_bridge` remains only for `/clock`. All DDS pinning reverted.
  5. `/opx/cloud` pub/sub is RELIABLE (not sensor-data QoS): retransmits make
     medium-size clouds robust without kernel tuning. **On the Jetson, still do
     the PX4-recommended sysctl** (`net.core.rmem_max=2147483647`, same for
     `wmem_max`) before flying.
  6. SITL runs on **sim time**: `/clock` bridged from gz, all opx nodes get
     `use_sim_time:=true` (lockstep means PX4 time == sim time, so offboard
     setpoint timestamps stay consistent).
  7. **Planner bug**: the A* search box was a ±3 m corridor around start→goal —
     narrower than the 8 m wall in front of it, so "no path" despite an easy
     lateral detour. Search box is now the full rolling map around the drone.
  Debugging tips that earned their keep: `gz topic -i -t <topic>` shows WHICH
  ADDRESS publishers advertise on; `/proc/<pid>/environ` shows what a running
  node actually inherited; a stale `ros2 daemon` poisons CLI type resolution
  (`ros2 daemon stop`); `ros2 topic hz/echo` QoS-adaptation can lie — probe with
  a small rclpy script matching the exact QoS instead.
- **2026-07-22 — flight-behavior iteration** (runs 7-13, ulog-driven; compare
  `vehicle_local_position` vs `vehicle_local_position_groundtruth` — SITL logs
  ground truth, use it early!). Fixes that landed, in order:
  1. Controller: **turn-before-move** — PX4 translates regardless of yaw, so on
     sharp heading changes the drone accelerated into space the camera had never
     seen (hit a pillar exactly this way). Now it holds + yaws until aligned.
  2. Planner: vertical steps cost 2x in A* (paths stop dipping toward the deck);
     map insertion gated on yaw rate <0.5 rad/s (mid-rotation clouds smear
     obstacles into phantom voxels → runaway detours).
  3. Controller: **ground-referenced map frame** — PX4's EKF z origin sits
     wherever the baro initialized (1-2 m above ground!). All /opx z values are
     now relative to the takeoff surface; the offset is re-added only when
     setpoints go back to PX4.
  4. `RESET_PARAMS=1 ./scripts/run_sitl.sh` — PX4 persists learned sensor cal in
     `rootfs/parameters.bson`; SITL crashes corrupt it (mag cal, baro bias).
  5. `scripts/set_sitl_params.py` — this sim's baro gives the EKF metres of
     altitude error; `EKF2_HGT_REF=GPS` + `EKF2_BARO_CTRL=0` fixed z tracking
     (verified: xy_err ~0.2 m, z err <0.9 m vs ground truth after).
  6. `robot_radius` 0.6→0.85 in SITL (shortcut smoothing corner-cuts at exactly
     the inflated boundary; tracking error ate the real margin).
  ~~Open issue: intermittent EKF divergence + runaway detours~~ → all explained
  by the root cause below.
- **2026-07-22 — ROOT CAUSE FOUND & FIXED: cloud frame convention.** A bag of
  `/opx/map_cloud` showed 30k phantom voxels and the pillar only appearing at
  1 m range. Inspecting the raw cloud with the drone parked: all points at
  z = −0.25 (ground below camera), x = forward — **Gazebo Harmonic depth clouds
  are FLU (x fwd, y left, z up), NOT optical convention**. We had stamped them
  `camera_optical` since day one, rotating the whole world 90° twice: the ground
  became phantom walls, real obstacles landed in wrong places, and every
  "EKF divergence"/"runaway detour"/"map poisoning" symptom followed. Fix:
  `cloud_frame:=camera_link` in `sitl_camera.launch.py` (the real OAK-D pipeline
  keeps `camera_optical` — depthai/`depth_image_proc` do use optical convention).
  **Lesson: verify sensor frame conventions empirically on day one** — park the
  robot, look at the raw numbers, check the ground plane is where it should be.
- **2026-07-22 — first fully clean mission** (run 17): 3 GPS waypoints through
  the whole obstacle course, zero planner holds, no failure-detector events,
  landed at home. Min clearances: pillar_1 1.13 m, wall 0.84 m, pillar_2 1.59 m,
  pillar_3 4.66 m, building 1.15 m, pillar_4 1.08 m. Verified against
  `vehicle_local_position_groundtruth` in the ulog.
- **2026-07-31 — GPS mission from QGroundControl.** The stack was always
  GPS-based internally (waypoints are lat/lon → EKF-referenced local ENU), but
  waypoints were hand-authored. Now `mission_node` reads QGC `.plan` files
  directly (JSON parsed via yaml-cpp, since JSON ⊂ YAML), so you plan on QGC's
  map and feed the file. New `opx_gps` world sets its GPS origin to the sample
  plan's home (Colombo, 6.929431/79.861859) and places a 5-obstacle slalom+gate
  on the 18 m takeoff→land leg. Obstacle placement math: convert the plan's
  land lat/lon to ENU with the same equirectangular formula the controller uses
  (`north=(lat-home_lat)·deg2rad·R`, `east=(lon-home_lon)·deg2rad·R·cos(home_lat)`),
  then drop obstacles at fractions `t` along the unit vector with lateral perp
  offsets. **Verified**: flew the leg, cleared all obstacles (min 0.75 m),
  landed 0.75 m from the plan's exact land coordinate (6.9293292 vs planned
  6.9293225), no failsafes. Key gotcha: the **world's `spherical_coordinates`
  must equal the plan's home** or the local obstacles and the GPS waypoints
  won't line up.
- **2026-07-23 — performance pass + dense world.** Sim was far below real time
  and RViz showed no pointcloud. Fixes:
  1. **Rendering was the bottleneck**: stock OakD-Lite model renders RGB at
     1920×1080@30 + depth 640×480@30, on the iGPU/software (GPU util was 0%).
     `opx_bringup/models/OakD-Lite` now shadows PX4's model with RGB 640×360@10
     and depth 320×240@15 (far clip 12 m), and `run_sitl.sh` forces NVIDIA
     PRIME offload (`__NV_PRIME_RENDER_OFFLOAD=1`). **RTF: ~0.97.**
  2. Pipeline: `gz_cloud_source` now drops inf/out-of-range points, caps output
     at 10 Hz; planner `point_stride` 4→2 (source cloud is 4× smaller);
     map_cloud publishing skipped when RViz isn't subscribed.
  3. **RViz pointcloud fix**: it was empty because RViz ran on wall clock while
     the stack is on sim time (TF lookups failed), plus inf points in the cloud.
     Use `./scripts/rviz.sh` — launches RViz with `use_sim_time`, correct
     config, and a scrubbed env (snap-confined shells crash Qt otherwise).
  4. **New dense world** `opx_dense` (`./scripts/run_sitl.sh opx_dense` +
     `missions/sitl_dense.yaml`): pillar field → full-width wall with a single
     3.5×3.5 m **doorway** (no way around) → 8 m **hall corridor** → exit
     pillars. Verified clean: both doorway transits dead-center (x −0.24/+0.04,
     z≈2.5 after descending from 4 m cruise), hall clearance 2.37 m, pillar
     worst 0.87 m, zero holds, no failsafe events.
- **2026-07-23 — dynamic obstacle support, verified**: raycast free-space
  clearing in the planner (NavRL-inspired), `persistence` 10→6 s (now just a
  fallback), and a patrolling `moving_box` actor added to the SITL world
  crossing leg 1. RGB camera image bridged + RViz CameraView panel added.
  Verification run: full mission clean with **zero holds** — static clearances
  0.50–4.38 m, moving box cleared by 4.29 m; the map's box voxels tracked the
  actor at ~1 m/s with a stable voxel count (clearing carves the trail — no
  smear). See section 8.

## 8. Dynamic obstacle avoidance

Concepts borrowed from [NavRL](https://github.com/Zhefan-Xu/NavRL) /
CERLAB's dynamic map (we import the *mapping* idea, not the RL policy — the
policy needs Isaac-Sim training infra and a safety shield; see future work):

- **Raycast free-space clearing** (`opx_planner`, `raycast_clear` param, on by
  default): every camera ray that reaches distance *r* proves the voxels before
  *r* are empty, so they are demoted/erased on the spot. A moved obstacle now
  vanishes from the map within a few frames instead of waiting out the decay.
  `clear_stride` subsamples rays for CPU (default: every 3rd accepted point).
  Known limitation: gz encodes "no return" as `inf` with no recoverable ray
  direction, so obstacles in front of open sky are only forgotten by
  `persistence` decay (now 6 s, demoted from primary mechanism to fallback).
- **Test asset**: `opx_obstacles.sdf` contains `moving_box` — a red 0.8×0.8×3 m
  actor patrolling east-west across leg 1 at y=17, ~1 m/s. Actors are kinematic
  but rendering sensors see them, which is exactly what the stack maps. Watch
  the voxels appear *and get carved away* behind it in RViz.
- The rest of the pipeline needs no change: 3 Hz replanning + carrot tracking
  reacts to map updates; hold-and-wait covers an obstacle parking on the path.
  This handles walking-speed obstacles; it is NOT a guarantee against fast
  movers (see future work).

## Future work / references

- [NavRL (Zhefan-Xu)](https://github.com/Zhefan-Xu/NavRL): their
  velocity-obstacle **safety shield** between planner output and the FCU is the
  right next layer for fast dynamic obstacles (ours only replans at 3 Hz); the
  trained RL policy itself could replace the A* local planner on the Jetson
  (they ship ONNX inference) once the ROS2 interfaces are aligned.
- Track *velocity* of dynamic voxels (NavRL/CERLAB cluster + Kalman approach)
  to lead moving obstacles rather than react to their last seen position.
- Wall clearance (0.84 m) is the tightest margin — consider `robot_radius` 1.0
  if field obstacles are large/flat.
