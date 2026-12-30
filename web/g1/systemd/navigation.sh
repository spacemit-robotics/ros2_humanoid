#!/usr/bin/env bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Executed only by the user unit. systemd owns the entire cgroup, including odometry's setsid children.
set -eo pipefail
# shellcheck source=/dev/null
source "$HOME/spacemit_robot/output/staging/setup.bash"
root="$HOME/.ros/g1_web"
name=g1_rgbd_map
if [[ -f "$root/selected" ]]; then
    read -r name < "$root/selected"
fi
[[ -n "$name" && "$name" != *[./]* ]] || exit 1
db="$root/maps/$name.db"
if [[ "$name" == g1_rgbd_map ]]; then
    db="$HOME/.ros/g1_rgbd_map.db"
fi
odom="$HOME/start_odom.sh"
if [[ ! -x "$odom" ]]; then
    odom="$HOME/spacemit_robot/output/staging/lib/humanoid/start_odom.sh"
fi
for path in "$db" "$FASTRTPS_DEFAULT_PROFILES_FILE" "$HOME/g1_navigation_connection.json" "$odom"; do
    if [[ ! -s "$path" || ! -r "$path" ]]; then
        echo "Missing navigation input: $path" >&2
        exit 1
    fi
done
[[ ! -L "$db" ]] || exit 1
trap 'exit 0' INT TERM
ros2 launch humanoid g1_cmd_vel_bridge.launch.py \
    connection_file:="$HOME/g1_navigation_connection.json" control_release_timeout_s:=20 &
ros2 launch humanoid g1_fact_tf.launch.py &
"$odom" &
ros2 launch humanoid g1_rgbd_slam.launch.py localization:=true database_path:="$db" &
ros2 launch humanoid g1_rgbd_nav2.launch.py &
# Any unexpected exit tears down the other components. Never restart a motion stack automatically.
wait -n || true
echo "A navigation process exited unexpectedly" >&2
exit 1
