#!/usr/bin/env bash
# CMB-117 end-to-end harness driver: one headless campaign run of one arm on one scene, recorded.
#
#   nix develop -c evidence-out/cmb-117/harness/run_arm.bash ARM SCENE SEED OUT_JSON [extra launch args]
#
# ARM   gt_pins        the ground-truth evidence path (the pins `just demo gt:=true` carries)
#       sensor_class   baseline.launch.py's shipped defaults (class-signature identity)
#       learned        identity_source:=learned (depth proposals + identity ladder), sensor lanes
#       gt_labels      identity_source:=ground_truth (same sensor geometry, simulator SKUs)
# SCENE sensor_acceptance | dense | showcase | e2e (a generated scene: SEED is its seed)
# SEED  an integer is passed as scenario_seed (fixtures without a randomization block ignore it)
#
# One simulator slot, one leased ROS domain, one launch, one recorder, no retries. The launch is
# stopped by explicit PID. The record is written even on a timeout (outcome TIMEOUT).
set -euo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"

if [[ -z "${RESTOCKER_ISOLATION_TAG:-}" ]]; then
  export GZ_PARTITION=restocker_cmb117
  export RESTOCKER_SIM_SLOTS="${RESTOCKER_SIM_SLOTS:-2}"
  exec "$repo_root/scripts/with_simulator_slot.bash" python3 \
    "$repo_root/scripts/domain_isolation.py" --seed cmb117 -- "${BASH_SOURCE[0]}" "$@"
fi

arm="$1" scene="$2" seed="$3" out="$4"
shift 4
work_dir="${CMB117_WORK_DIR:-$HOME/dev/cmb117-work}"

case "$scene" in
  e2e)
    [[ "$seed" =~ ^[0-9]+$ ]] || { echo "scene e2e needs an integer seed" >&2; exit 2; }
    scene_dir="$work_dir/scenes"
    pool="${E2E_POOL:-split}"
    # The ground-truth evidence path cannot hold a box (the world state snapshot decoder refuses
    # one), so its paired control runs the same scene without the boxes.
    tag="" nb=()
    if [[ "$arm" == gt_pins ]]; then tag="_nb" nb=(--no-boxes); fi
    python3 "$repo_root/tools/generate_e2e_scene.py" --seed "$seed" --pool "$pool" --out "$scene_dir" \
      --tag "$tag" ${nb[@]+"${nb[@]}"}
    products="$scene_dir/scene_${seed}${tag}.products.yaml"
    lanes="$scene_dir/scene_${seed}${tag}.lanes.yaml"
    products_arg="$products" lanes_arg="$lanes"
    extra=(
      world:="$repo_root/ros_ws/src/restocker_gazebo/worlds/restocking_showcase.sdf"
      bundle_scenario:=true
      scene_materials:="$repo_root/ros_ws/src/restocker_gazebo/config/showcase_materials.yaml"
    )
    timeout_default=5400
    ;;
  sensor_acceptance)
    products=sensor_acceptance_products.yaml lanes=sensor_acceptance_lanes.yaml
    extra=()
    ;;
  dense)
    products=dense_restock_products.yaml lanes=dense_restock_lanes.yaml
    extra=()
    ;;
  showcase)
    products=showcase_products.yaml lanes=showcase_lanes.yaml
    extra=(
      world:="$repo_root/ros_ws/src/restocker_gazebo/worlds/restocking_showcase.sdf"
      bundle_scenario:=true
      scene_materials:="$repo_root/ros_ws/src/restocker_gazebo/config/showcase_materials.yaml"
    )
    ;;
  *) echo "unknown scene $scene" >&2; exit 2 ;;
esac
if [[ "$scene" != e2e ]]; then
  products_arg="$repo_root/ros_ws/src/restocker_gazebo/config/$products"
  lanes_arg="$repo_root/ros_ws/src/restocker_world_state/config/$lanes"
  timeout_default=1800
fi
timeout_sec="${E2E_TIMEOUT_SEC:-$timeout_default}"

case "$arm" in
  gt_pins)
    arm_args=(
      lane_observation_topic:=/perception/ground_truth/lane_observations
      object_observation_topic:=/perception/object_observations
      tray_overview_perception:=false
      tray_confirm_perception:=false
      product_observation_max_age:=2.0
      selection_object_max_age_ms:=2000
      lane_evidence_validity_ms:=60000
      maximum_observation_age_ms:=2000
      placement_require_column_growth:=false
    )
    ;;
  sensor_class) arm_args=() ;;
  learned) arm_args=(identity_source:=learned) ;;
  gt_labels) arm_args=(identity_source:=ground_truth) ;;
  *) echo "unknown arm $arm" >&2; exit 2 ;;
esac

# A generated e2e scene is already a pure function of its seed: the launch's randomization (which
# needs a scenario with a randomization block) is not used.
seed_args=()
[[ "$seed" == "fixed" || "$scene" == e2e ]] || seed_args=(scenario_seed:="$seed")

launch_pid=""
# The launch's descendants, as explicit PIDs (never a name pattern): the simulator can outlive an
# interrupted launch, so they are listed before the launch is stopped and reaped after.
descendants() {
  local child
  for child in $(pgrep -P "$1" 2>/dev/null); do
    echo "$child"
    descendants "$child"
  done
}
cleanup() {
  [[ -n "$launch_pid" ]] || return 0
  local tree pid
  tree="$(descendants "$launch_pid")"
  if kill -0 "$launch_pid" 2>/dev/null; then
    kill -INT "$launch_pid" 2>/dev/null || true
    for _ in $(seq 1 40); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 1; done
    kill -0 "$launch_pid" 2>/dev/null && kill -KILL "$launch_pid" 2>/dev/null || true
  fi
  for pid in $tree; do kill -TERM "$pid" 2>/dev/null || true; done
  sleep 3
  for pid in $tree; do kill -KILL "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM

absent_lane_policy="$repo_root/ros_ws/log/cmb117_lane_policy_state.absent"
"$repo_root/scripts/with_workspace.bash" ros2 launch restocker_bringup baseline.launch.py \
  gui:=false rviz:=false planning_smoke:=false motion_enabled:=true controller_timeout:=60.0 \
  task_execution_timeout_ms:=180000 autonomous_campaign:=true campaign_restart_acknowledged:=true \
  campaign_max_cycles:=0 lane_policy_state:="$absent_lane_policy" \
  scenario_config:="$products_arg" \
  lane_semantics:="$lanes_arg" \
  ${arm_args[@]+"${arm_args[@]}"} ${extra[@]+"${extra[@]}"} ${seed_args[@]+"${seed_args[@]}"} \
  "$@" &
launch_pid=$!

"$repo_root/scripts/with_workspace.bash" python3 \
  "$repo_root/evidence-out/cmb-117/harness/e2e_record.py" \
  --arm "$arm" --scene "$scene" --seed "$seed" --out "$out" --timeout-sec "$timeout_sec"
cp "$lanes_arg" "${out%.json}.lanes.yaml"
[[ "$scene" != e2e ]] || cp "${scene_dir}/scene_${seed}${tag}.truth.json" "${out%.json}.truth.json"
echo "run_arm: wrote $out"
