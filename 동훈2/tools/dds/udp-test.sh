#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
state=${1:?kernel helper directory required}
[[ "$state" == validation/dds/kernel.* && -f "$state/original" ]] || exit 2
trap 'touch "$state/done"' EXIT
for m in 4 8 16; do
  touch "$state/request$m"
  for ((i=0;i<45;i++)); do
    [[ $(sysctl -n net.core.rmem_max) == $((m*1048576)) ]] && break
    sleep 1
  done
  [[ $(sysctl -n net.core.rmem_max) == $((m*1048576)) ]] || exit 1
  TAG="k${m}_" tools/dds/test.sh udp16
done
TAG=k16_ tools/dds/test.sh udp4 udp8
if [[ "${VERIFY:-}" == 1 ]]; then
  python3 tools/dds/summary.py
  chosen=$(python3 tools/dds/choose.py)
  echo "Validating $chosen"
  TAG=long_ SECONDS_TEST=305 tools/dds/test.sh "$chosen"
  tools/dds/control.sh "$chosen"
fi
