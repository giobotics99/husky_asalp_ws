#!/usr/bin/env bash
# Record one closed-loop trial of Table 3 (02/12/2026).  bash record_trial.sh S1 asalp 03
# -> ~/asalp/trials/<scenario>_<config>_<run>/ (rosbag2, mcap). Stop with Ctrl+C at the end of the run.
set -e
S=${1:?scenario S1|S2|S3}; C=${2:?config geometric|closed|asalp}; N=${3:?run number}
OUT=${TRIALS:-$HOME/asalp/trials}/${S}_${C}_${N}
mkdir -p "$(dirname "$OUT")"
NS=/a300_00062
ros2 bag record -s mcap -o "$OUT" \
  $NS/tf $NS/tf_static $NS/platform/odom/filtered $NS/cmd_vel $NS/platform/cmd_vel \
  $NS/amcl_pose $NS/plan $NS/local_plan $NS/evaluation $NS/local_costmap/costmap \
  /perception/semantic_grid /perception/timing /perception/segmented_image \
  $NS/navigate_to_pose/_action/status
