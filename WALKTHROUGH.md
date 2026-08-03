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

```bash
source /opt/ros/humble/setup.bash
source /home/scouts-jetson-002/RGBD-Obstacle-Avoidance-PX4/ros2_ws/install/setup.bash

ros2 launch opx_bringup hardware.launch.py mission:=missions/field_test.yaml
```

- **uXRCE-DDS transport is the internal Ethernet switch, not TELEM2 serial**
  (see 2026-07-27 log entry — the serial route was a dead end on this specific
  Holybro Jetson Baseboard; PX4 docs for *this* baseboard recommend Ethernet).
  `MicroXRCEAgent` runs as a systemd service (`microxrce-agent.service`,
  `udp4 -p 8888`), enabled at boot.
- Jetson `enP8p1s0` (internal switch NIC): static `192.168.0.1/24`, persisted
  via NetworkManager. `dnsmasq` (DHCP-only, `port=0`, scoped to `enP8p1s0`
  only) hands the FMU a lease in `192.168.0.10–50` — the FMU's Ethernet is a
  DHCP *client*, not static, despite docs suggesting a fixed default.
- PX4 params: `MAV_1_CONFIG=0` (freed TELEM2, harmless leftover from the
  serial attempt), `MAV_2_CONFIG=0` (freed Ethernet from MAVLink),
  `UXRCE_DDS_CFG=1000` (Ethernet), `UXRCE_DDS_PRT=8888`,
  `UXRCE_DDS_AG_IP=-1062731775` (signed int32 encoding of `192.168.0.1` —
  note the param is a **signed** int32, so any agent IP starting `128–255`
  needs `value - 2^32`, not the raw unsigned encoding PX4's own docs example
  uses for a `10.x.x.x` address).
- OAK-D Pro via `depthai_ros_driver_v3` (apt: `ros-humble-depthai-ros-driver-v3`,
  matches WALKTHROUGH's depthai 3.7.1) producing `/opx/cloud`.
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
- **2026-07-27 — hardware-phase environment setup + PX4↔Jetson link war
  story** (this box: Jetson Orin Nano on the actual Holybro Jetson Baseboard,
  FMU wired via the board's internal TELEM2/UART1 + Ethernet switch, fresh
  JetPack image). Installed ROS 2 Humble, colcon/rosdep, `depthai-ros-driver-v3`
  + udev rules for the OAK-D Pro, `dialout` group, and built
  `Micro-XRCE-DDS-Agent` v2.4.3 from source (no arm64 apt package). Built
  `px4_msgs` (~12 min) + all four `opx_*` packages clean.
  Chain of causes finding the real PX4↔Jetson transport, in order:
  1. **Device tree is the stock NVIDIA devkit carrier's, not Holybro's** — this
     module was flashed while sitting on the reference carrier, then moved
     onto the Holybro baseboard. Turned out to be a red herring: Holybro's
     docs confirm TELEM2 is hard-wired internally to Jetson `UART1`
     (`/dev/ttyTHS1`), same as the reference carrier's header UART — no
     custom device tree needed. Zero bytes on `ttyTHS1`/`ttyTHS2` at any baud
     was NOT a pinmux problem.
  2. **`MAV_1_CONFIG` was still bound to TELEM2**, fighting the uXRCE-DDS
     client for the same physical port — `uxrce_dds_client status` reported
     `running` the whole time regardless, which is misleading: that only
     means the module started, not that it's getting bytes onto the wire.
     Fixed with `param set MAV_1_CONFIG 0`, but this alone did not fix the
     link (see next points) — turned out this baseboard doesn't use TELEM2
     for the companion link at all.
  3. **PX4 docs for *this specific* baseboard** (not the generic uXRCE-DDS
     serial guide) reveal the intended companion link is the **internal
     Ethernet switch**, with `UXRCE_DDS_CFG=1000` meaning *Ethernet*, not
     "USB" as the raw number suggests out of context. `MAV_2_CONFIG` needed
     the same treatment as TELEM2 (`param set MAV_2_CONFIG 0`) to free the
     Ethernet port from its default MAVLink instance.
  4. **`UXRCE_DDS_AG_IP` is a signed int32.** PX4's own docs example
     (`10.41.10.1` → `170461697`) happens to fit in signed range, which hides
     that this is signed, not unsigned. Any agent IP with first octet ≥ 128
     (e.g. `192.168.0.1` → unsigned `3232235521`) overflows a signed int32 and
     QGC silently rejects/reverts it. Fix: subtract 2^32
     (`192.168.0.1` → `-1062731775`).
  5. **The FMU's Ethernet is a DHCP client, not statically configured** —
     despite docs implying a fixed default (`10.41.10.2`), `ifconfig` in the
     MAVLink shell showed the real default was a stale `192.168.0.3` lease
     from before, and `0.0.0.0` after a clean reboot with no DHCP server
     present. Fixed by running `dnsmasq` on the Jetson scoped to the internal
     NIC only (`interface=enP8p1s0`, `bind-interfaces`, `port=0` to disable
     DNS and avoid conflicting with `systemd-resolved`, `dhcp-range=
     192.168.0.10,192.168.0.50`) — the FMU (hostname `nuttx`) now leases
     reliably on every boot.
  6. **`MicroXRCEAgent` logging is block-buffered when piped/redirected** —
     `timeout N MicroXRCEAgent ... 2>&1` killed via SIGTERM silently drops
     buffered log lines, making a working link look completely silent even
     at `-v 6`. Use `stdbuf -oL -eL` (or just don't pipe through `timeout`)
     when debugging its output live.
  7. Verified end-to-end: session established, 65 `/fmu/*` topics visible via
     `ros2 topic list`, ~100 Hz on `/fmu/out/sensor_combined` (`ros2 topic hz`
     lies here too — its default reliable QoS doesn't match PX4's
     best-effort publishers; use a small rclpy script with explicit
     `BEST_EFFORT`/`VOLATILE` QoS instead, same gotcha as the SITL notes
     above). `MicroXRCEAgent udp4 -p 8888` now runs as a systemd service
     (`microxrce-agent.service`, `Restart=always`), enabled at boot.
- **2026-07-28 — first real OAK-D Pro bring-up on the Jetson, two bugs found**:
  1. **USB hub brownout, not a cable/depthai bug.** First connection attempts
     threw repeated `X_LINK_ERROR` / "Couldn't read data from stream" every
     ~6-7s regardless of which USB3 port the camera used. Kernel dmesg showed
     why: at each failure the **entire onboard USB hub reset**, taking the
     keyboard and mouse down at the same timestamp as the camera — the OAK-D
     Pro's IR dot projector + stereo pipeline draws more current than the
     hub's power budget under sustained load. Raising `usbfs_memory_mb`
     (16→1024, via a udev rule matching `idVendor==03e7` since usbcore is
     built-in on this kernel) did *not* fix it — a red herring that looked
     plausible from the depthai-on-embedded troubleshooting literature but
     didn't match this failure signature. Real fix: powered Y-cable injecting
     external 5V directly to the camera instead of drawing through the
     Jetson's hub port. Zero errors after, sustained.
  2. **`cloud_relay` QoS bug, hardware-only** (`opx_perception/cloud_relay.cpp`):
     hardcoded `RELIABLE` on both the `/opx/cloud` publisher *and* the `input`
     subscriber. Fine in SITL because `gz_cloud_source` happens to publish
     reliable, but `depth_image_proc::PointCloudXyzNode` (the real OAK-D Pro
     pipeline) publishes `BEST_EFFORT` — an incompatible match in DDS, so
     `cloud_relay` silently received nothing on hardware (`ros2 topic info
     --verbose` on `/oakd/points` showed the mismatch directly). This was
     never hit before because nobody had run the hardware camera pipeline
     until now. Fix: subscriber now uses `SensorDataQoS()` to match upstream;
     publisher stays `RELIABLE` as originally designed for `/opx/cloud`'s
     large-message robustness. Verified: `/opx/cloud` at 13-20 Hz, zero
     `X_LINK_ERROR` over a sustained 35s+ run.
  3. Debugging note: composable-node launches (`oakd_pro.launch.py`) leave
     orphaned `component_container`/`cloud_relay`/`static_transform_publisher`
     processes behind if you kill only the `ros2 launch` wrapper — multiple
     leftover instances then fight over the same camera device and produce
     misleading instability. `pkill -f` patterns were unreliable in this
     session for unclear reasons; killing by explicit PID from `ps aux` was
     the only fully reliable method found. Always verify the process list is
     actually empty before the next retest, don't trust the kill command's
     exit code alone.
- **2026-07-28 — full `hardware.launch.py` stack test (still no motors
  connected — safe dry run) found the real FMU firmware is PX4 v1.17.0, not
  v1.15.4 as WALKTHROUGH assumed** (checked via QGC Vehicle Setup → Firmware).
  This produced two more bugs, both about message versioning:
  1. **`px4_msgs` was on `release/1.15`.** `VehicleStatus`'s wire layout
     changed between 1.15 and 1.17, so FastDDS rejected every sample:
     `Change payload size of '104' bytes is larger than the history payload
     size of '99' bytes and cannot be resized` — a silent, per-message drop
     with no crash, easy to miss. Fixed: `git checkout release/1.17` in
     `ros2_ws/src/px4_msgs` (branch exists upstream, matches the firmware
     `X.Y.0` exactly), full rebuild of `px4_msgs` + everything depending on
     it (`opx_control`, `opx_planner`).
  2. **PX4's message-versioning suffixes some *topic names* with `_v1` once
     the wire format is versioned — independent of the px4_msgs fix above.**
     Confirmed via `ros2 topic info /fmu/out/<name> --verbose`: on this
     firmware, plain `/fmu/out/vehicle_status` and
     `/fmu/out/vehicle_local_position` both show **0 live publishers** —
     they exist as names in the graph but nothing writes to them — while
     `vehicle_status_v1` / `vehicle_local_position_v1` show 1. `vehicle_
     attitude` and `vehicle_odometry` did *not* need the suffix (still
     published unversioned). There's no way to know which topics need it
     without checking the live graph on the actual firmware — don't assume
     from PX4-Autopilot's `dds_topics.yaml` on GitHub, it doesn't reflect the
     runtime version-suffixing behavior. Fixed in `mission_node.cpp`
     (subscriptions to `vehicle_local_position_v1`/`vehicle_status_v1`).
     `vehicle_angular_velocity` has **no live publisher under either name**
     on this firmware (disabled in the default `dds_topics.yaml` — a
     firmware/build-time config, not fixable from the Jetson side); left
     as-is since it only feeds `/opx/odom`'s angular-velocity twist fields,
     which default harmlessly to zero.
  3. A stale long-running `MicroXRCEAgent` session can hold onto pre-fix
     type/topic state after a client-side (px4_msgs) rebuild. After changing
     px4_msgs, restart both `microxrce-agent.service` *and* reboot the FMU
     together for a truly clean re-handshake — restarting just one left
     `vehicle_status` still showing 0 publishers.
  4. Verified end-to-end with the corrected topics: `/opx/odom` at a solid
     50 Hz, `/opx/cloud` still 13-20 Hz, planner and mission_node both up
     with zero errors. `hardware.launch.py` itself was also stale — it
     started its own `MicroXRCEAgent serial --dev /dev/ttyTHS1` (the
     TELEM2 approach that turned out not to apply to this baseboard) instead
     of relying on the systemd service; removed that `ExecuteProcess` and
     updated the docstring to match the real Ethernet setup.
- **2026-07-30 — Cyclone DDS evaluated as an alternative RMW** (motivation:
  ground-station visibility over the Jetson's WiFi, `wlP1p1s0`, on
  `ROS_DOMAIN_ID=30`, separate from the internal PX4 Ethernet subnet).
  Two real findings, one false alarm:
  1. **`MicroXRCEAgent`'s domain is NOT controlled by its
     `XRCE_DOMAIN_ID_OVERRIDE` env var in practice** — that override only
     applies when the *client* requests the special
     `UXR_CLIENT_DOMAIN_ID_TO_OVERRIDE_WITH_ENV` sentinel, and PX4 doesn't;
     it always requests an explicit domain id. Confirmed by testing
     `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (the proven-working vendor)
     with only `ROS_DOMAIN_ID=30` changed — `/fmu/*` topics vanished even
     though nothing about the DDS vendor changed, isolating the cause to
     the domain mismatch alone. **The actual, PX4-side fix is the
     `UXRCE_DDS_DOM_ID` parameter** — set that (matching `ROS_DOMAIN_ID`)
     and reboot, since PX4's own client is what decides its domain, not
     anything on the agent/Jetson side. Not yet applied on this vehicle
     (deferred); until it is, keep `ROS_DOMAIN_ID=0` for anything that
     needs to see the PX4 bridge.
  2. **False alarm, corrected same session: Cyclone DDS *does*
     interoperate with the agent's embedded Fast-DDS.** First read of
     `ros2 topic list` showing zero `/fmu/*` topics under Cyclone DDS (even
     on matching domain 0) looked like a cross-vendor incompatibility.
     Cyclone's own trace log (`Tracing/Verbosity=fine`) proved otherwise:
     full SPDP participant discovery (`entity_name="/px4_micro_xrce_dds"`)
     *and* full SEDP endpoint discovery (245 matching entries, one per
     `rt/fmu/...` topic, correct types) both completed within about a
     second. A direct `rclpy` subscription confirmed real data flow:
     ~100 Hz on `/fmu/out/sensor_combined`, and the full stack
     (`mission_node`, `planner_node`) hit a solid 50 Hz on `/opx/odom`.
     **The introspection CLI (`ros2 topic list`/`echo`/`hz`) specifically
     fails to enumerate the agent's topics under Cyclone DDS** — it
     appears to depend on ROS graph metadata (`ros_discovery_info`) that
     `MicroXRCEAgent`, a raw DDS participant rather than an
     `rclcpp`/`rmw`-based node, never publishes; Fast-DDS's rmw layer
     apparently has a fallback that papers over this, Cyclone's doesn't.
     Practical upshot: Cyclone DDS is safe to use for real nodes/data:
     only the CLI introspection tools misreport the agent's own topics by
     name — cosmetic, not a functional limitation.
  3. `CYCLONEDDS_URI=file:~/.ros/cyclonedds.xml` (single slash after the
     scheme, tilde-expanded by bash) intermittently failed with
     `can't open configuration file` / `rmw_create_node: failed to create
     domain`, while the RFC 8089-correct triple-slash form
     (`file://$HOME/.ros/cyclonedds.xml`, expands to
     `file:///home/...`) worked reliably. Use the triple-slash form.
  4. Current state (as of this entry): reverted to the proven baseline —
     default RMW (Fast-DDS), `ROS_DOMAIN_ID` unset (0) — then Cyclone DDS
     was re-enabled on top of that same domain 0 (`RMW_IMPLEMENTATION=
     rmw_cyclonedds_cpp`, `CYCLONEDDS_URI=file://$HOME/.ros/cyclonedds.xml`
     in `.bashrc`, config at `~/.ros/cyclonedds.xml`: `NetworkInterface
     name="wlP1p1s0" multicast="true"`, `AllowMulticast=true`, a
     `Peers/Peer Address="localhost"` for reliable same-host discovery).
     `ROS_DOMAIN_ID=30` is NOT set — that still needs `UXRCE_DDS_DOM_ID=30`
     on the FMU first, deferred until ready to do both sides together.
  5. **Follow-up, same day: Cyclone DDS reverted entirely — real bug, not
     cosmetic this time.** Launching `oakd_pro.launch.py` (the composable-node
     container hosting the `depthai_ros_driver`, `point_cloud_xyz`, and
     `oakd_state_publisher` together) under Cyclone DDS produced a repeating
     internal error across every node in the process —
     `invalid data size` / `string data is not null-terminated, at
     ./src/serdata.cpp:384` — and the depthai driver never even reached its
     "Starting driver" log line, let alone connected to the camera. Isolated
     by running the *identical* launch command with only
     `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` prefixed: connected and "Driver
     ready" within 2 seconds, zero errors. Simple pub/sub (a bare `rclpy`
     subscription, `mission_node`/`planner_node`) worked fine under Cyclone
     DDS in the earlier finding above — this is specific to the
     composable-node-container + depthai-driver combination, likely a
     string-serialization edge case in whatever parameters/diagnostics that
     driver publishes. Given this actually blocks the camera (not just CLI
     introspection), reverted `.bashrc` to the proven baseline: default RMW
     (Fast-DDS), `ROS_DOMAIN_ID=0` only. `~/.ros/cyclonedds.xml` left in
     place, unused, for whenever this is revisited — if so, budget time to
     root-cause the serdata bug before relying on it for the camera pipeline
     again, and don't assume the earlier "just a CLI gotcha" finding
     generalizes to every node.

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
