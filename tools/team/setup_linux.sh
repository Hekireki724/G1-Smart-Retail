#!/usr/bin/env bash
# Prepare a fresh Linux simulation instance. Do not launch any services.
set -euo pipefail
cd "$(dirname "$0")/../.."
: "${CONDA_PREFIX:?Activate the G1 conda environment first}"
root="$(realpath -m "${1:-../g1-live}")"
cfg="${2:-tools/team/instance.example.json}"
python -B tools/team/configure_instance.py "$cfg" --output "$root"
install_group() {
  local group="$1" target="$2"
  env -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u http_proxy -u https_proxy -u all_proxy \
    python -m pip --isolated install --disable-pip-version-check --no-deps --target "$root/$target" \
      -r "tools/team/requirements-$group.txt"
}
install_group locomotion app/runtime/locomotion/python
install_group media app/runtime/media/python
install_group navigation navigation/python_lib
(
  cd "$root"
  set +u
  source app/scripts/use_b.sh
  python -B app/scripts/check_simulation_inputs.py
)
echo "Instance ready at $root. No service has been started."
