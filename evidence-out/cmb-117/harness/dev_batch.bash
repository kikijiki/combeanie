#!/usr/bin/env bash
# CMB-117 dev batch: one arm over a list of dev seeds, one run at a time, each recorded and scored
# into ~/dev/cmb117-work/runs/dev/. Train and validation seeds only (the held-out seeds are never
# passed to this script). One run per (arm, seed); a failed run is kept and reported, never re-run.
#
#   nix develop -c evidence-out/cmb-117/harness/dev_batch.bash ARM TIMEOUT_SEC SEED [SEED...]
set -uo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
arm="$1" timeout_sec="$2"; shift 2
out_dir="${CMB117_WORK_DIR:-$HOME/dev/cmb117-work}/runs/dev"
mkdir -p "$out_dir"
export RESTOCKER_SIDECAR_DIR="${RESTOCKER_SIDECAR_DIR:-$HOME/dev/cmb117-work/sidecar}"
for seed in "$@"; do
  out="$out_dir/${arm}_${seed}.json"
  if [[ -f "$out" ]]; then echo "batch: $arm $seed already recorded, not re-run"; continue; fi
  echo "batch: $arm $seed start $(date -u +%FT%TZ)"
  E2E_TIMEOUT_SEC="$timeout_sec" "$repo_root/evidence-out/cmb-117/harness/run_arm.bash" \
    "$arm" e2e "$seed" "$out" > "$out_dir/${arm}_${seed}.log" 2>&1
  echo "batch: $arm $seed end rc=$? $(date -u +%FT%TZ)"
done
echo "batch: $arm done"
