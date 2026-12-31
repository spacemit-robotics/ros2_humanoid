#!/usr/bin/env bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Executed only by the user unit. systemd owns the entire cgroup, including odometry's setsid children.
set -eo pipefail
# shellcheck source=/dev/null
source "$HOME/spacemit_robot/output/staging/setup.bash"
root="$HOME/.ros/g1_web"
working=
if [[ -f "$root/mapping" ]]; then
    read -r working < "$root/mapping"
fi
inputs=("$FASTRTPS_DEFAULT_PROFILES_FILE" "$HOME/g1_navigation_connection.json")
nav_args=()
bridge_args=()
if [[ -n "$working" ]]; then
    # The mapping launch passes -d to RTAB-Map. Never point it at an existing file.
    [[ "$working" =~ ^(slam|manual)_[0-9]{8}_[0-9]{6}(_[0-9]+)?$ ]] || exit 1
    db="$root/maps/$working.db"
    if [[ -e "$db" || -L "$db" || -e "$root/trash/$working.db" ]]; then
        echo "Refusing to overwrite a map: $db" >&2
        exit 1
    fi
    slam_args=(database_path:="$db")
    if [[ "$working" == manual_* ]]; then
        # Never route Nav2 or another /cmd_vel publisher into manual mapping.
        bridge_args=(cmd_vel_topic:=/g1_web/teleop_cmd_vel)
    else
        nav_args=(mapping:=true)
    fi
else
    name=g1_rgbd_map
    if [[ -f "$root/selected" ]]; then
        read -r name < "$root/selected"
    fi
    [[ -n "$name" && "$name" != *[./]* ]] || exit 1
    db="$root/maps/$name.db"
    if [[ "$name" == g1_rgbd_map ]]; then
        db="$HOME/.ros/g1_rgbd_map.db"
    fi
    inputs+=("$db")
    slam_args=(localization:=true database_path:="$db")
fi
if [[ "$working" != manual_* ]]; then
    controller=rpp
    if [[ -f "$root/controller" ]]; then
        IFS= read -r controller < "$root/controller"
    fi
    case "$controller" in
        rpp|omni) nav_args+=("controller:=$controller") ;;
        *) echo "Invalid G1 navigation controller" >&2; exit 1 ;;
    esac
fi
odom="$HOME/start_odom.sh"
if [[ ! -x "$odom" ]]; then
    odom="$HOME/spacemit_robot/output/staging/lib/humanoid/start_odom.sh"
fi
for path in "${inputs[@]}" "$odom"; do
    if [[ ! -s "$path" || ! -r "$path" ]]; then
        echo "Missing navigation input: $path" >&2
        exit 1
    fi
done
[[ ! -L "$db" ]] || exit 1
launchers=()
odom_pid=
launch() {
    # Bash ignores SIGINT in background jobs. Let each launch process handle one SIGINT itself.
    /usr/bin/env --default-signal=INT ros2 launch humanoid "$@" &
    launchers+=("$!")
}
shutdown_navigation() {
    trap - EXIT INT TERM
    local pid
    for pid in "${launchers[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    if [[ -n "$odom_pid" ]]; then
        kill -TERM "$odom_pid" 2>/dev/null || true
    fi
    # Keep the unit alive while RTAB-Map writes the database. systemd bounds this wait.
    wait || true
}
trap shutdown_navigation EXIT
trap 'exit 0' INT TERM
launch g1_cmd_vel_bridge.launch.py \
    connection_file:="$HOME/g1_navigation_connection.json" control_release_timeout_s:=20 "${bridge_args[@]}"
launch g1_fact_tf.launch.py
"$odom" &
odom_pid=$!
launch g1_rgbd_slam.launch.py "${slam_args[@]}" sigterm_timeout:=30
if [[ "$working" != manual_* ]]; then
    launch g1_rgbd_nav2.launch.py "${nav_args[@]}"
fi
# Any unexpected exit tears down the other components. Never restart a motion stack automatically.
wait -n || true
echo "A navigation process exited unexpectedly" >&2
exit 1
