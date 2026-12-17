#!/bin/bash
set -e
cd "$(dirname "$0")/../.."
old=$(sysctl -n net.core.rmem_max)
sudo -v
state=$(mktemp -d validation/perception/session.XXXXXX)
echo "$old" > "$state/original"
trap 'sudo sysctl -w net.core.rmem_max="$old"' EXIT
trap 'exit 130' INT TERM
sudo sysctl -w net.core.rmem_max=16777216
echo "Ready. Ctrl+C restores $old"
for ((i=0;i<1500;i++)); do [[ -e "$state/done" ]] && break; sleep 1; done
