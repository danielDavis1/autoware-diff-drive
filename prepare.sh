#!/usr/bin/env bash
# Restore into a new directory outside the public repository. No ROS nodes are run.
set -euo pipefail
repo="$(cd "$(dirname "$0")" && pwd)"
private="$(realpath -e "${1:?provide extracted private directory}")"
target="$(realpath -m "${2:?provide a new workspace path}")"
case "$target/" in "$repo/"*|"$private/"*) echo "Choose a separate workspace" >&2; exit 1;; esac
umask 077
mkdir "$target"
cp -a "$private/upstream/autoware_humble" "$private/drivers" "$private/map" "$private/mid360.json" "$target/"
mkdir "$target/integration_ws"
cp -a "$repo/integration_ws/src" "$target/integration_ws/"
for path in core/autoware_core universe/autoware_universe launcher/autoware_launch; do
  (cd "$target/autoware_humble/src/$path" && git apply --no-index "$repo/patches/${path##*/}.patch")
done
python3 - "$target" <<'PY'
from pathlib import Path
import sys, yaml
root = Path(sys.argv[1])
config = root / "integration_ws/src/pb2025_sensor_bringup/config/mid360_driver.param.yaml"
data = yaml.safe_load(config.read_text())
data["/**"]["ros__parameters"]["user_config_path"] = str(root / "mid360.json")
config.write_text(yaml.safe_dump(data, sort_keys=False))
PY
