#!/bin/bash
set -e
dir=$(cd "$(dirname "$0")" && pwd)
mode=$1
shift
case "$mode" in
 original) ;;
 shm8|shm16|shm32|udp|udp4|udp8|udp16) export FASTRTPS_DEFAULT_PROFILES_FILE="$dir/$mode.xml";;
 *) exit 2;;
esac
exec "$@"
