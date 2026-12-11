#!/bin/sh
# Copy the Raspberry Pi's run folders to the laptop.
# Usage: tools/pi/fetch_logs.sh [ssh-host] [destination]
#   default host: ugrp3-hotspot   default destination: logs/pi in this repository
#
# logs/ is not in Git: copy what should be kept to the team's data repository (../tvc-data).
# Each run on the Pi is one folder in ~/tvc-logs (controller.csv, bag/, settings/, run.txt;
# see launch/vehicle.launch.py). Folders already copied are skipped; nothing is deleted on
# the Pi. Files there are owned by root (written from the container): read access is enough.
set -e
HOST="${1:-ugrp3-hotspot}"
cd "$(dirname "$0")/../.."
DEST="${2:-logs/pi}"
mkdir -p "$DEST"
for run in $(ssh "$HOST" 'ls -1 ~/tvc-logs 2>/dev/null'); do
    if [ -e "$DEST/$run" ]; then
        continue
    fi
    echo "fetching $run"
    ssh "$HOST" "tar czf - -C ~/tvc-logs '$run'" | tar xzf - -C "$DEST"
done
echo "runs in $DEST:"
ls -1 "$DEST" | tail -15
