#!/bin/bash
# Restore only files touched by the link. Preserve the current versions, too.
set -eo pipefail
cd "$(dirname "$0")/../.."
a=validation/backups/perception-1797262963.tar.gz
sha256sum -c "$a.sha256"
files=(tools/morai_left_lattice.py tools/perception/detect.py tools/perception/node.py)
copy=$(mktemp validation/backups/lidar-link.XXXXXX.tar.gz)
tar -czf "$copy" tools/lidar_link "${files[@]}"
tar -xzf "$a" -- "${files[@]}"
echo "Restored the previous planner and detector. Link code saved in $copy."
