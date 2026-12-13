#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
preset=${1:-}
case "$preset" in
  nx) flags=(-DG1_BACKEND=TENSORRT -DG1_DDS=ON -DG1_SIM=OFF) ;;
  sim) flags=(-DG1_BACKEND=ORT -DG1_DDS=ON -DG1_SIM=ON) ;;
  local) flags=(-DG1_BACKEND=ORT -DG1_DDS=OFF -DG1_SIM=ON -DG1_VIEWER=ON) ;;
  smoke) flags=(-DG1_BACKEND=ORT -DG1_DDS=OFF -DG1_SIM=ON -DG1_VIEWER=OFF) ;;
  *) echo "Usage: scripts/build.sh {nx|sim|local|smoke} [additional CMake options]" >&2; exit 2 ;;
esac
shift

unpack_dependency() {
  local archive=$1 strip=${2:-0}
  local cache="$root/build/deps" name destination staged
  name=$(basename -- "$archive" .tar.gz)
  destination="$cache/$name"
  if [[ ! -d "$destination" ]]; then
    mkdir -p -- "$cache"
    staged=$(mktemp -d "$cache/$name.XXXXXXXX")
    if ! tar -xzf "$archive" --strip-components="$strip" -C "$staged"; then
      rm -rf -- "$staged"
      return 1
    fi
    if ! mv -T -- "$staged" "$destination"; then
      rm -rf -- "$staged"
      [[ -d "$destination" ]] || return 1
    fi
  fi
  printf '%s\n' "$destination"
}

arch=$(uname -m)
if ! command -v cmake >/dev/null; then
  cmake_archive="$root/deps/cmake-3.31.10-tools-$arch.tar.gz"
  if [[ ! -f "$cmake_archive" ]]; then
    echo "缺少 CMake。请安装 cmake 和 C++ 编译器。" >&2
    exit 1
  fi
  cmake_dir=$(unpack_dependency "$cmake_archive" 1)
  export PATH="$cmake_dir/bin:$PATH"
fi

if [[ ( "$preset" == sim || "$preset" == nx ) && -z ${UNITREE_SDK2_SOURCE:-} && -z ${UNITREE_SDK2_PREFIX:-} ]]; then
  if [[ -f "$root/deps/unitree_sdk2/CMakeLists.txt" ]]; then
    UNITREE_SDK2_SOURCE="$root/deps/unitree_sdk2"
  elif [[ -f "$root/deps/unitree_sdk2-b7fec602.tar.gz" ]]; then
    UNITREE_SDK2_SOURCE=$(unpack_dependency "$root/deps/unitree_sdk2-b7fec602.tar.gz")
  fi
fi
if [[ "$preset" != nx && ( -z ${ORT_ROOT:-} || -z ${MUJOCO_ROOT:-} ) ]]; then
  sim_archive="$root/deps/sim-ort1.22.0-mujoco3.3.6-$arch.tar.gz"
  if [[ ! -f "$sim_archive" ]]; then
    echo "此架构需要通过 ORT_ROOT 和 MUJOCO_ROOT 指定仿真库。" >&2
    exit 1
  fi
  sim_dir=$(unpack_dependency "$sim_archive")
  ORT_ROOT=${ORT_ROOT:-$sim_dir/ort}
  MUJOCO_ROOT=${MUJOCO_ROOT:-$sim_dir/mujoco}
fi
if [[ ( "$preset" == sim || "$preset" == local ) && -z ${GLFW_ROOT:-} && -f "$root/deps/glfw-3.4-$arch.tar.gz" ]]; then
  GLFW_ROOT=$(unpack_dependency "$root/deps/glfw-3.4-$arch.tar.gz")
fi
if [[ "$preset" == nx && -z ${ORT_ROOT:-} ]]; then
  if [[ ! -f "$root/deps/ort-motion-aarch64.tar.gz" ]]; then
    echo "请通过 ORT_ROOT 指定 aarch64 版 ONNX Runtime 的安装目录。" >&2
    exit 1
  fi
  ORT_ROOT=$(unpack_dependency "$root/deps/ort-motion-aarch64.tar.gz")
fi
prefix=${UNITREE_SDK2_PREFIX:-/opt/unitree_robotics}
if [[ -n ${CMAKE_PREFIX_PATH:-} ]]; then
  prefix+=";${CMAKE_PREFIX_PATH//:/;}"
fi
build_dir=${G1_BUILD_DIR:-$root/build/$preset}
cmake -S "$root" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release \
  "-DCMAKE_PREFIX_PATH=$prefix" "-DUNITREE_SDK2_SOURCE=${UNITREE_SDK2_SOURCE:-}" \
  "-DORT_ROOT=${ORT_ROOT:-}" "-DMUJOCO_ROOT=${MUJOCO_ROOT:-}" \
  "-DGLFW_ROOT=${GLFW_ROOT:-}" \
  "${flags[@]}" "$@"
cmake --build "$build_dir" --parallel "${G1_BUILD_JOBS:-2}"
