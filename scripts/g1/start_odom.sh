#!/usr/bin/env bash
set -eo pipefail

export ROS_DOMAIN_ID=73
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/spacemit_robot/application/ros2/humanoid/config/g1/g1_fastdds.xml"
if [[ ! -r "$FASTRTPS_DEFAULT_PROFILES_FILE" ]]; then
  printf 'Cannot read Fast DDS profile: %s\n' "$FASTRTPS_DEFAULT_PROFILES_FILE" >&2
  exit 1
fi
pids=()

cleanup() {
  trap - EXIT INT TERM
  local pid
  for pid in "${pids[@]}"; do
    # Each ROS command has its own process group, including launch children.
    kill -TERM -- "-$pid" 2>/dev/null || true
  done
  for pid in "${pids[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

printf '[1/3] Starting MID360 driver (ROS_DOMAIN_ID=%s)...\n' "$ROS_DOMAIN_ID"
setsid bash -e -c '
  source /opt/fastlio2_ros2/setup.bash
  exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
    -r __node:=g1_mid360_driver \
    -p user_config_path:="$HOME/spacemit_robot/application/ros2/humanoid/config/g1/MID360_g1_multicast.json" \
    -p xfer_format:=1 \
    -p multi_topic:=0 \
    -p data_src:=0 \
    -p publish_freq:=10.0 \
    -p output_data_type:=0 \
    -p frame_id:=livox_frame
' &
pids+=("$!")
sleep 2
kill -0 "${pids[0]}"

printf '[2/3] Starting FAST-LIO mapping...\n'
setsid bash -e -c '
  source /opt/fastlio2_ros2/setup.bash
  exec ros2 run fast_lio fastlio_mapping --ros-args \
    --params-file /opt/fastlio2_ros2/install/share/fast_lio/config/mid360.yaml \
    -p pcd_save.pcd_save_en:=false
' &
pids+=("$!")
sleep 2
kill -0 "${pids[1]}"

printf '[3/3] Starting fastlio_odom launch...\n'
setsid bash -e -c '
  source "$HOME/spacemit_robot/output/staging/setup.bash"
  exec ros2 launch humanoid fastlio_odom.launch.py
' &
pids+=("$!")

printf 'All commands started. Press Ctrl+C to stop them all.\n'
# Shut down the remaining commands if any one exits.
wait -n "${pids[@]}"
