#!/usr/bin/env bash
# Source in a dedicated B development shell. No running service is changed.
b_app="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
b_prefix=@G1_CONDA@
export PATH="$b_prefix/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
export CONDA_PREFIX="$b_prefix"
unset PYTHONHOME PYTHONPATH LD_PRELOAD QT_PLUGIN_PATH QT_QPA_PLATFORM_PLUGIN_PATH
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
for b_activation in "$b_prefix"/etc/conda/activate.d/*.sh; do
  source "$b_activation"
done
export PYTHONPATH="$b_app:$b_app/../navigation/python_lib${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH="$b_app/runtime/locomotion/python:$b_app/drivers:$PYTHONPATH"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$b_app/drivers:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export G1_EXECUTION_BACKEND=joint_policy
export G1_SCAN_ORIGIN_X=0.30
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=216
export GZ_PARTITION=g1_course_acceptance_216
export G1_B_API_PORT=9280
export G1_B_OBSERVER_PORT=9281
export G1_RUNTIME_DIR="$b_app/runtime"
export ROS_HOME="$G1_RUNTIME_DIR/ros"
export ROS_LOG_DIR="$ROS_HOME/log"
export XDG_CACHE_HOME="$G1_RUNTIME_DIR/cache"
export XDG_CONFIG_HOME="$G1_RUNTIME_DIR/config"
export XDG_DATA_HOME="$G1_RUNTIME_DIR/local/share"
export XDG_RUNTIME_DIR="$G1_RUNTIME_DIR/xdg"
export TMPDIR="$G1_RUNTIME_DIR/tmp"
export GZ_LOG_PATH="$G1_RUNTIME_DIR/gz_logs"
export MPLCONFIGDIR="$G1_RUNTIME_DIR/cache/matplotlib"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=4
mkdir -p "$ROS_LOG_DIR" "$XDG_CACHE_HOME" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME" \
  "$XDG_RUNTIME_DIR" "$TMPDIR" "$GZ_LOG_PATH" "$MPLCONFIGDIR" "$G1_RUNTIME_DIR/locks"
chmod 700 "$XDG_RUNTIME_DIR"
export GZ_IP=127.0.0.1
export ROS_LOCALHOST_ONLY=1
export NO_PROXY="${NO_PROXY:+$NO_PROXY,}localhost,127.0.0.1"
export no_proxy="${no_proxy:+$no_proxy,}localhost,127.0.0.1"
export LP_NUM_THREADS=4
export GZ_HOMEDIR="$G1_RUNTIME_DIR/local/gz"
export ROS_LOG_LEVEL=WARN
unset b_activation b_prefix
