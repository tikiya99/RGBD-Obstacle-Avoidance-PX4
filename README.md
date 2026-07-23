# RGBD Obstacle Avoidance for PX4

GPS-waypoint missions with onboard RGB-D obstacle avoidance for a Holybro X500
(PX4) + Jetson + OAK-D Pro. ROS 2 Humble, native PX4 uXRCE-DDS, Gazebo Harmonic
SITL first, real hardware second.

- **Read [WALKTHROUGH.md](WALKTHROUGH.md)** — architecture, build/run commands,
  and the complete debugging log (every trap in this stack is documented there).
- `ros2_ws/src/opx_*` — planner (rolling voxel map + A*, raycast clearing),
  offboard mission controller, camera pipelines, bringup.
- `missions/` — GPS waypoint YAMLs; `scripts/` — SITL/RViz helpers.

Quick start (SITL):

```bash
./scripts/run_sitl.sh                # or: ./scripts/run_sitl.sh opx_dense
ros2 launch opx_bringup sitl.launch.py rviz:=false \
    mission:=$PWD/missions/sitl_test.yaml
./scripts/rviz.sh
```

Architecture inspired by [CERLAB-UAV-Autonomy](https://github.com/Zhefan-Xu/CERLAB-UAV-Autonomy)
and [NavRL](https://github.com/Zhefan-Xu/NavRL), rebuilt natively for
ROS 2 + uXRCE-DDS. PX4 v1.15.4 and `px4_msgs@release/1.15` are cloned locally
(gitignored) — see WALKTHROUGH §2-4 for environment setup.
