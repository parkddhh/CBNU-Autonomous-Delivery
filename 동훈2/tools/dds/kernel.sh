#!/bin/bash
# Run in a terminal as the regular user. Only sysctl requires sudo.
set -eo pipefail
cd "$(dirname "$0")/../.."
base=$(sysctl -n net.core.rmem_max)
[[ "$base" == 212992 ]] || { echo "Unexpected initial value $base"; exit 1; }
sudo -v
state=$(mktemp -d validation/dds/kernel.XXXXXX)
echo "$base" > "$state/original"
restore() {
  sudo sysctl -w net.core.rmem_max="$base"
}
trap restore EXIT
trap 'exit 130' INT TERM
echo "Waiting for UDP test. Ctrl+C restores the original value."
for m in 4 8 16; do
  for ((i=0;i<900;i++)); do
    [[ -f "$state/request$m" ]] && break
    sleep 1
  done
  [[ -f "$state/request$m" ]] || exit 1
  sudo sysctl -w net.core.rmem_max=$((m*1048576))
done
for ((i=0;i<600;i++)); do
  [[ -f "$state/done" ]] && exit 0
  sleep 1
done
