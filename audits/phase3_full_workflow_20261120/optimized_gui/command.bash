source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
phase:=3 arm_only_trial:=dual_arm_xy enable_base_assist:=true \
phase3_extended_travel:=true arm_xy_world_x_m:=1.0 arm_xy_world_y_m:=0.5 \
leader_base_world_x_m:=0.8 leader_base_world_y_m:=0.5 arm_xy_speed_m_s:=0.002 \
dual_arm_virtual_damping_ns_m:=0.5 phase3_y_damping_ns_m:=0.05 \
follower_control_rate_hz:=50 dual_arm_follow_tolerance_m:=0.01 \
headless:=false gui_nvidia_offload:=true record_data:=true keep_gui_open:=false \
ros_domain_id:=209 output_directory:=/home/dars5070/ros2_humble_ws/audits/phase3_full_workflow_20261120/optimized_gui/case
