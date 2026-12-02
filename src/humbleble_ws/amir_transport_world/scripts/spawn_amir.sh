#!/usr/bin/env bash
# Reuse the installed namespaced AMIR launch; do not create unconfigured models.
# Run against an existing validation server with the same IGN_PARTITION.
set -eo pipefail
scenario=${1:?Usage: spawn_amir.sh avoid|over|regrasp [leader.urdf follower.urdf]}
case "$scenario" in avoid|over|regrasp) ;; *) echo 'Unknown scenario' >&2; exit 2;; esac
: "${IGN_PARTITION:?Export the existing validation server IGN_PARTITION first}"
args=(scenario:="$scenario" start_simulator:=false spawn_robots:=true
      record_data:=false ign_partition:="$IGN_PARTITION" ros_domain_id:="${ROS_DOMAIN_ID:-230}")
if [ -n "${2:-}" ]; then
  if [ -z "${3:-}" ]; then echo 'Provide separate expanded leader and follower URDFs with their own namespaces.' >&2; exit 2; fi
  args+=(leader_description_file:="$(realpath "$2")"
         follower_description_file:="$(realpath "${3:-$2}")")
fi
exec ros2 launch amir_transport_world validation_world.launch.py "${args[@]}"
