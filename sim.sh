#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$root/scripts/launch_args.sh"
parse_launch_args "$@"
viewer=(--viewer)
motion_viewer=false
cycle=false
set --
for arg in "${launch_args[@]}"; do
  if [[ "$arg" == --headless ]]; then
    viewer=()
  elif [[ "$arg" == --cycle ]]; then
    cycle=true
  elif [[ "$arg" == --motion-viewer ]]; then
    motion_viewer=true
  else
    set -- "$@" "$arg"
  fi
done
if [[ ${1:-} == --help ]] || (( $# != 0 && $# != 4 )) ||
   { $unitree && $motion_viewer; } ||
   { $cycle && { ! $unitree || (( $# != 0 )); }; } ||
   { $motion_viewer && (( $# != 0 || ${#viewer[@]} == 0 )); }; then
  echo "      bash sim.sh --unitree [--cycle | --headless [秒 vx vy wz]] [--policy ID] [--motion ID]"
  echo "用法: bash sim.sh [--headless] [时长秒 前向速度 侧向速度 偏航角速度] [--config YAML] [--policy 步行策略] [--motion [槽位=]动作]…"
  echo "      bash sim.sh --motion-viewer [--config YAML] [--policy 步行策略] [--motion [槽位=]动作]…"
  if [[ ${1:-} == --help ]]; then exit 0; fi
  exit 2
fi

key=$(printf '%s:%s' "$root" "$(uname -m)" | cksum)
if $unitree; then
  mode=--unitree-viewer
  preset=local
  if $cycle; then
    mode=--unitree-cycle
    preset=smoke
  elif (( ${#viewer[@]} == 0 || $# == 4 )); then
    mode=--unitree-run
    preset=smoke
  fi
  export G1_BUILD_DIR=${G1_BUILD_DIR:-$root/build/unitree-$preset-${key%% *}}
  bash "$root/scripts/build.sh" "$preset"
  exec "$G1_BUILD_DIR/bin/g1_sim" "$mode" "$root" "$@" "${config_args[@]}"
fi

export G1_BUILD_DIR=${G1_BUILD_DIR:-$root/build/sim-${key%% *}}
bash "$root/scripts/build.sh" sim
bin="$G1_BUILD_DIR/bin"

if $motion_viewer; then
  exec "$bin/g1_sim" --motion-viewer "$root" "${config_args[@]}"
fi

"$bin/g1_sim_dds" "$root" "${viewer[@]}" "$@" "${config_args[@]}" &
bridge=$!
cleanup() {
  kill -TERM "$bridge" 2>/dev/null || true
  wait "$bridge" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$bin/g1_ctrl" --sim "$root" lo "${config_args[@]}"
wait "$bridge"
trap - EXIT
