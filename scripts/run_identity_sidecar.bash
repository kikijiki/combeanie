#!/usr/bin/env bash
# Run the identity ladder service (/identify_object) from the sidecar environment that
# scripts/setup_identity_sidecar.bash built. Used by the launch files when identity_source is
# `learned`; it refuses to start, naming what is missing, rather than idling on UNKNOWN.
#
#   run_identity_sidecar.bash [extra ROS arguments]
#
# Environment: RESTOCKER_SIDECAR_DIR (default ~/.local/share/restocker/identity-sidecar),
# RESTOCKER_SIDECAR_THREADS (default 3: the CPU threads of the models), HF_HOME.
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
dir="${RESTOCKER_SIDECAR_DIR:-$HOME/.local/share/restocker/identity-sidecar}"
threads="${RESTOCKER_SIDECAR_THREADS:-3}"
"$repo_root/scripts/setup_identity_sidecar.bash" --check >&2
if gxx_lib="$(g++ -print-file-name=libstdc++.so.6 2>/dev/null)" && [[ "$gxx_lib" == /* ]]; then
  gxx_dir="$(dirname "$gxx_lib")"
  export LD_LIBRARY_PATH="$gxx_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export HF_HOME="${HF_HOME:-$dir/hf}" HF_HUB_OFFLINE=1 HF_HUB_DISABLE_IMPLICIT_TOKEN=1
export OMP_NUM_THREADS="$threads" MKL_NUM_THREADS="$threads" OPENBLAS_NUM_THREADS="$threads"
config="$repo_root/ros_ws/src/restocker_perception/config"
if [[ -d "$repo_root/ros_ws/install/restocker_perception" ]]; then
  config="$(ls -d "$repo_root"/ros_ws/install/restocker_perception/share/restocker_perception/config)"
fi
exec "$dir/venv/bin/python" -m restocker_perception.identity.ladder_node --ros-args \
  -p registry_path:="$dir/registry" \
  -p whitener_path:="$config/identity_ladder_whitener.npz" \
  -p config_path:="$config/identity_ladder_config_r4.json" \
  -p backend:=siglip2 -p backend_revision:=75de2d55ec2d0b4efc50b3e9ad70dba96a7b2fa2 \
  -p ocr_threads:="$threads" -p barcode_enabled:=false \
  -p use_sim_time:=true "$@"
