#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$root/scripts/launch_args.sh"
parse_launch_args "$@"
set -- "${launch_args[@]}"
if [[ ${1:-} == --help ]] || (( $# > 1 )); then
  echo "用法: bash nx.sh [--unitree] [机器人网卡] [--config YAML] [--policy 步行策略] [--motion [槽位=]动作]…。不带网卡只检查 CUDA 推理。"
  if [[ ${1:-} == --help ]]; then exit 0; fi
  exit 2
fi
if [[ $(uname -m) != aarch64 ]]; then
  echo "请在 G1 的 Jetson Orin NX 上运行 ./nx.sh。本机仿真使用 ./sim.sh。" >&2
  exit 1
fi

key=$(printf '%s' "$root" | cksum)
export G1_BUILD_DIR=${G1_BUILD_DIR:-$root/build/nx-${key%% *}}
bash "$root/scripts/build.sh" nx
controller="$G1_BUILD_DIR/bin/g1_ctrl"
if (( $# == 0 )); then
  exec "$controller" --check "$root" "${config_args[@]}"
fi
"$controller" --probe "$1" "$root" "${config_args[@]}"
mode=--real
if $unitree; then mode=--unitree; fi
exec "$controller" "$mode" "$root" "$1" "${config_args[@]}"
