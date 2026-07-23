#!/usr/bin/env bash
# RViz for the OPX stack, launched safely from ANY shell (including snap-
# confined ones like VSCode's integrated terminal, which otherwise crash Qt).
# Runs on sim time so TF lookups match the SITL clocks — without this the
# pointcloud/map displays stay empty.
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec env -i \
    HOME="$HOME" USER="$USER" LANG="${LANG:-en_US.UTF-8}" \
    DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" \
    XDG_RUNTIME_DIR="/run/user/$(id -u)" \
    PATH=/usr/bin:/bin \
    ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    bash -c "source /opt/ros/humble/setup.bash && \
             source '$DIR/ros2_ws/install/setup.bash' && \
             rviz2 -d '$DIR/ros2_ws/src/opx_bringup/rviz/opx.rviz' \
                   --ros-args -p use_sim_time:=true"
