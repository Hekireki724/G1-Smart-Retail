#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/use_b.sh"
cd "$b_app"
exec 9>"$G1_RUNTIME_DIR/locks/stack.lock"
flock -n 9 || { echo "Course simulation is already running." >&2; exit 1; }
# A new Gazebo world starts on the configured initial floor. Invalidate previous snapshots.
python -B - <<'PY'
from pathlib import Path
import json
runtime=Path('runtime')
active=runtime/'district/active_scene.json'
active.write_text(json.dumps({'scene_id':json.loads(Path('config/district.json').read_text())['initial_scene'],'epoch':0}))
for name in ('locomotion/logs/state.json','locomotion/logs/arms_cmd.json','locomotion/logs/arms_state.json'):
    (runtime/name).unlink(missing_ok=True)
PY
exec ros2 launch "$b_app/launch/g1_codex.launch.py" port:=9280 observer_port:=9281 headless:=true max_linear:=1.0 max_angular:=0.3 arrival_radius:=0.12 "$@"
