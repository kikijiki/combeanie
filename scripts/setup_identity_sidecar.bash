#!/usr/bin/env bash
# Set up (or check) the identity sidecar: the out-of-flake environment `identity_source:=learned`
# needs (CMB-ADR-0023). Run inside the flake:
#
#   nix develop -c scripts/setup_identity_sidecar.bash [--hf-from DIR] [--check]
#
# It creates a virtual environment (sees the flake's Python packages), installs the pinned
# dependencies, fetches the two pretrained models (no token; public models) into a Hugging Face
# cache, builds the product registry from the simulated product renders (the registered products
# of the split file, no training: embeddings come from the pretrained model as published) and the
# {registry product id: lane SKU} map, and records every version and sha256 in setup.json.
# --check verifies an existing setup and exits non-zero, naming what is missing.
#
# State lives in $RESTOCKER_SIDECAR_DIR (default ~/.local/share/restocker/identity-sidecar), never
# in the repository.
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
src="$repo_root/ros_ws/src"
dir="${RESTOCKER_SIDECAR_DIR:-$HOME/.local/share/restocker/identity-sidecar}"
siglip_revision=75de2d55ec2d0b4efc50b3e9ad70dba96a7b2fa2
florence_revision=00921df66db728a9ceb750f5eca43e5c203a2051
splits="$src/restocker_benchmarks/config/perception_splits_v8.json"
hf_from="" check=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --hf-from) hf_from="$2"; shift 2 ;;
    --check) check=1; shift ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done

fail() { echo "identity sidecar: $*" >&2; exit 1; }
# The pip wheels (torch) need the C++ runtime, which the flake's shell does not put on the loader
# path: take it from the shell's compiler.
if gxx_lib="$(g++ -print-file-name=libstdc++.so.6 2>/dev/null)" && [[ "$gxx_lib" == /* ]]; then
  gxx_dir="$(dirname "$gxx_lib")"
  export LD_LIBRARY_PATH="$gxx_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
py="$dir/venv/bin/python"
export HF_HOME="${HF_HOME:-$dir/hf}"
export PYTHONPATH="$src/restocker_perception:$src/restocker_benchmarks:$src/restocker_gazebo${PYTHONPATH:+:$PYTHONPATH}"

check_setup() {
  [[ -x "$py" ]] || fail "no virtual environment at $dir/venv (run $0)"
  "$py" - <<'PY' || fail "the virtual environment lacks torch/transformers/onnxruntime/rapidocr"
import importlib
for name in ("torch", "transformers", "onnxruntime", "rapidocr_onnxruntime", "cv2", "numpy"):
    importlib.import_module(name)
PY
  [[ -f "$dir/registry/registry.json" ]] || fail "no registry at $dir/registry (run $0)"
  [[ -f "$dir/sku_map.yaml" ]] || fail "no sku map at $dir/sku_map.yaml (run $0)"
  [[ -f "$dir/setup.json" ]] || fail "no setup record at $dir/setup.json (run $0)"
  HF_HUB_OFFLINE=1 "$py" - <<PY || fail "the pretrained models are not in the cache at $HF_HOME (run $0)"
from huggingface_hub import snapshot_download
snapshot_download("google/siglip2-base-patch16-224", revision="$siglip_revision")
snapshot_download("florence-community/Florence-2-base", revision="$florence_revision")
PY
  echo "identity sidecar: ok ($dir)"
}

if [[ "$check" == 1 ]]; then
  check_setup
  exit 0
fi

mkdir -p "$dir"
if [[ ! -x "$py" ]]; then
  python3 -m venv --system-site-packages "$dir/venv"
fi
"$py" -m pip install --quiet -r "$src/restocker_perception/requirements-sidecar.txt"
"$py" -m pip install --quiet --no-deps --ignore-requires-python rapidocr-onnxruntime==1.4.4

if [[ -n "$hf_from" && ! -e "$HF_HOME" ]]; then
  ln -s "$hf_from" "$HF_HOME"
fi
mkdir -p "$HF_HOME"
"$py" - <<PY
from huggingface_hub import snapshot_download
snapshot_download("google/siglip2-base-patch16-224", revision="$siglip_revision")
snapshot_download("florence-community/Florence-2-base", revision="$florence_revision")
PY

# The registry: the registered products of the split file, rendered from their textures.
rm -rf "$dir/registry"
skus=$("$py" - <<PY
import json
d = json.load(open("$splits"))
print(" ".join("--sku " + s for s in d["identity_round"]["registered_products"]))
PY
)
# shellcheck disable=SC2086
"$py" -m restocker_perception.registry.cli add-sim --registry "$dir/registry" $skus
"$py" -m restocker_perception.registry.cli embed --registry "$dir/registry" \
  --backend siglip2 --revision "$siglip_revision"
"$py" -m restocker_perception.registry.cli verify --registry "$dir/registry"

# {registry product id: lane SKU}, with the cylinder dimensions the geometry cross-check uses.
"$py" - <<PY
import json, yaml
from pathlib import Path
from restocker_perception.registry.model import Registry
labels = yaml.safe_load(Path("$src/restocker_gazebo/config/generated_product_labels.yaml").read_text())
rows = {r["sku"]: r for r in labels["products"]}
registry = Registry.load("$dir/registry")
dims = {
    "can": (0.033, 0.122), "small_bottle": (0.034, 0.200), "large_bottle": (0.045, 0.290),
}
out = {}
for record in registry.records():
    row = next(r for r in rows.values() if r["geometry_key"] == record.geometry_key)
    shape = row["shape"]
    kind = "cylinder" if shape in dims else ("box" if shape == "box" else "other")
    entry = {"sku": row["sku"], "shape": kind}
    if kind == "cylinder":
        entry["radius_m"], entry["height_m"] = dims[shape]
    out[record.product_id] = entry
Path("$dir/sku_map.yaml").write_text(yaml.safe_dump({"products": out}, sort_keys=True))
PY

"$py" - <<PY
import hashlib, json, subprocess, sys
from pathlib import Path
dir = Path("$dir")
def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
freeze = subprocess.run([sys.executable, "-m", "pip", "freeze", "--exclude-editable"],
                        capture_output=True, text=True).stdout.splitlines()
keep = [l for l in freeze if l.split("==")[0].lower().replace("_", "-") in
        {"torch", "transformers", "onnxruntime", "rapidocr-onnxruntime", "numpy", "pillow", "tokenizers", "safetensors"}]
record = {
    "python": sys.version.split()[0],
    "packages": keep,
    "siglip2_revision": "$siglip_revision",
    "florence2_revision": "$florence_revision",
    "splits_file_sha256": sha("$splits"),
    "registry_content_sha256": json.loads((dir / "registry" / "registry.json").read_text())["content_sha256"],
    "sku_map_sha256": sha(dir / "sku_map.yaml"),
    "whitener_sha256": sha("$src/restocker_perception/config/identity_ladder_whitener.npz"),
    "ladder_config_sha256": sha("$src/restocker_perception/config/identity_ladder_config_r4.json"),
}
(dir / "setup.json").write_text(json.dumps(record, indent=1, sort_keys=True) + "\n")
print(json.dumps(record, indent=1, sort_keys=True))
PY
check_setup
