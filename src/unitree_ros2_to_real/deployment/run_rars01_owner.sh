#!/usr/bin/env bash
## @file run_rars01_owner.sh
# @brief Resolve the deployed arm settings and run the existing arm-owner executable.
set -eo pipefail
: "${SIM2REAL_ROOT:?Set SIM2REAL_ROOT}"
: "${RARS_SDK_CONFIG_PATH:?Set the existing SDK configuration}"
: "${RARS_OWNER_LOCK_DIRECTORY:?Set shared owner lock directory}"
: "${RARS_OWNER_JOURNAL:?Set persistent owner journal}"
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ]]; then
  echo "Jazzy runtime required" >&2
  exit 1
fi
RARS_OWNER_OVERLAY="$SIM2REAL_ROOT/install_mission"
if [[ ! -x "$RARS_OWNER_OVERLAY/unitree_legged_real/lib/unitree_legged_real/rars_r3_owner" ]]; then
  RARS_OWNER_OVERLAY="$SIM2REAL_ROOT/install_r1"
fi
RARS_OWNER_PACKAGE="$RARS_OWNER_OVERLAY/unitree_legged_real"
RARS_OWNER_PROFILE="$RARS_OWNER_PACKAGE/share/unitree_legged_real/config/profiles/go2_rars01_commissioning.yaml"
if [[ ! -r "$RARS_OWNER_PROFILE" ]]; then
  printf 'Cannot read installed RARS01 profile: %s\n' "$RARS_OWNER_PROFILE" >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$RARS_OWNER_OVERLAY/setup.bash"
RARS_OWNER_ARGS=(--ros-args -p "sdk_config_path:=$RARS_SDK_CONFIG_PATH"
  -p "config_path:=$RARS_OWNER_PROFILE"
  -p connect_serial:=true -p read_only:=false
  -p "lock_directory:=$RARS_OWNER_LOCK_DIRECTORY" -p "journal_path:=$RARS_OWNER_JOURNAL")
if [[ -n "${RARS_DEVICE_PATH:-}" ]]; then
  RARS_OWNER_ARGS+=(-p "device_path:=$RARS_DEVICE_PATH")
fi
exec "$RARS_OWNER_PACKAGE/lib/unitree_legged_real/rars_r3_owner" "${RARS_OWNER_ARGS[@]}"
