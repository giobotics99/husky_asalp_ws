#!/usr/bin/env bash
# Record the MAPPING RUN of the paper (Sec. 3.2): RGB-D + TF + odometry while SLAM builds the map.
#   bash record_mapping.sh lab_piano_terra
# -> ~/asalp/mapping/<name>/ (rosbag2, mcap). Start it together with SLAM, stop it with Ctrl+C when the map is saved.
# These frames are the ones shown in the vocabulary viewer (subsampled 1 in 5 offline), so the site objects
# (cable on the floor, chairs, boxes, a person walking) must be in view during the run.
# Front camera: RGB (compressed, ~5 Hz) + its calibration + the camera_0 point cloud (320x200, the 3D points of
# the masks, exactly what the perception node uses online). Up to ~10 MB/s (cloud): ~6 GB per 10 min, check df -h.
set -e
NAME=${1:?mapping run name}
OUT=${MAPPING:-$HOME/asalp/mapping}/$NAME
if [ -e "$OUT" ]; then echo "$OUT exists already"; exit 1; fi
mkdir -p "$(dirname "$OUT")"
NS=/a300_00062
ros2 bag record -s mcap -o "$OUT" \
  $NS/tf $NS/tf_static \
  $NS/platform/odom/filtered $NS/cmd_vel /scan \
  $NS/oak_d_pro_w_front/image_color/compressed \
  $NS/oak_d_pro_w_front/image_color/calibration \
  $NS/sensors/camera_0/pointcloud
