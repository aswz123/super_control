#!/usr/bin/env bash

set -o pipefail

ROOT_DIR=$(cd "$(dirname "$0")" && pwd)
cd "$ROOT_DIR"

if ! command -v catkin_make >/dev/null 2>&1; then
	echo "catkin_make not found in PATH" >&2
	exit 127
fi

declare -a TARGETS=(
	"External_Module/SUPER/mars_uav_sim/mars_quadrotor_msgs:build/mars_quadrotor_msgs"
	"External_Module/SUPER/mars_uav_sim/marsim_render:build/marsim_render"
	"External_Module/SUPER/mars_uav_sim/perfect_drone_sim:build/perfect_drone_sim"
	"External_Module/SUPER/rog_map:build/rog_map"
	"External_Module/SUPER/super_planner:build/super_planner"
	"External_Module/SUPER/mission_planner:build/mission_planner"
)

SUCCESSFUL=()
FAILED=()

for target in "${TARGETS[@]}"; do
	IFS=":" read -r SRC_DIR BUILD_DIR <<<"$target"
	echo
	echo "[build_super] Building $SRC_DIR -> $BUILD_DIR"
	if catkin_make --source "$SRC_DIR" --build "$BUILD_DIR" "$@"; then
		SUCCESSFUL+=("$SRC_DIR")
	else
		FAILED+=("$SRC_DIR")
		if [[ ${STOP_ON_ERROR:-0} -eq 1 ]]; then
			echo "[build_super] Aborting because STOP_ON_ERROR=1" >&2
			break
		fi
	fi
done

echo
if ((${#FAILED[@]})); then
	echo "[build_super] Failed targets:"
	printf '  - %s\n' "${FAILED[@]}"
else
	echo "[build_super] All targets built successfully"
fi

if ((${#SUCCESSFUL[@]})); then
	echo "[build_super] Successful targets:"
	printf '  - %s\n' "${SUCCESSFUL[@]}"
fi

(( ${#FAILED[@]} == 0 ))