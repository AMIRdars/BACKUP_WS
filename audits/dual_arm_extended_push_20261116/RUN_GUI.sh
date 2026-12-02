#!/usr/bin/env bash
set -e
cd /home/dars5070/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  headless:=false gui_nvidia_offload:=true record_data:=true \
  forward_distance_m:=1.0 translation_velocity_m_s:=0.1 \
  dual_arm_push_distance_m:=auto
