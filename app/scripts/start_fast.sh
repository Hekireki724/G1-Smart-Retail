#!/usr/bin/env bash
# Use only from a configured instance. The ordinary ./course command stays unchanged.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
if [[ -f tools/team/snapshot.json ]]; then
    echo 'Configure an isolated instance first.' >&2
    exit 2
fi
if [[ $# -ne 1 || ( "$1" != start && "$1" != reload && "$1" != session ) ]]; then
    echo 'Usage: G1_SIM_CPUS=... bash app/scripts/start_fast.sh start|reload|session' >&2
    exit 2
fi
: "${G1_SIM_CPUS:?Set the CPU list for this machine, e.g. 24-39 on the team GPU 3 node}"
source app/scripts/use_b.sh
# Validate the selection before a reload can stop the old instance.
taskset -c "$G1_SIM_CPUS" python -B app/scripts/prepare_fast_renderer.py
export G1_FAST_SIM=1 G1_MEDIA_PROFILE=local_fast
exec taskset -c "$G1_SIM_CPUS" ./course "$1"
