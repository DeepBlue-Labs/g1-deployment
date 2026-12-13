#!/usr/bin/env bash
parse_launch_args() {
  unitree=false
  config_args=()
  launch_args=()
  while (( $# )); do
    case "$1" in
      --unitree) unitree=true; shift ;;
      --config|--policy|--motion)
        if (( $# < 2 )) || [[ -z $2 || $2 == --* ]]; then
          echo "缺少 $1 的参数" >&2
          return 2
        fi
        config_args+=("$1" "$2")
        shift 2 ;;
      *) launch_args+=("$1")
         shift ;;
    esac
  done
}
