#!/bin/sh
# Copy the vehicle code from this checkout to the Raspberry Pi (no Git needed on the Pi).
# Usage: tools/pi/deploy.sh [ssh-host]      default host: ugrp3-hotspot
#
# Writes a VERSION file next to the code (commit, uncommitted changes or not, date), which
# every run folder on the Pi then records. After a deploy that adds a node or changes a
# message, rebuild on the Pi:
#   cd ~/tvc-testbed/docker/pi && docker compose run --rm -T ros \
#       colcon build --symlink-install --packages-select tvc_msgs tvc_control
set -e
HOST="${1:-ugrp3-hotspot}"
cd "$(dirname "$0")/../.."
VERSION="$(git rev-parse --short HEAD 2>/dev/null || echo no-git)"
if [ -n "$(git status --porcelain -- src docker 2>/dev/null)" ]; then
    VERSION="$VERSION with uncommitted changes"
fi
printf '%s, deployed %s from %s\n' "$VERSION" "$(date '+%Y-%m-%d %H:%M')" "$(hostname)" > VERSION
trap 'rm -f VERSION' EXIT
# COPYFILE_DISABLE and --no-xattrs keep macOS from adding ._* AppleDouble files and
# xattr headers that the Pi's GNU tar warns about (2026-12-04).
COPYFILE_DISABLE=1 tar czf - --no-xattrs --exclude='__pycache__' --exclude='*.pyc' --exclude='._*' \
    src docker tests tvc.py requirements.txt VERSION \
    | ssh "$HOST" 'mkdir -p ~/tvc-testbed ~/tvc-logs && tar xzf - -C ~/tvc-testbed'
echo "deployed to $HOST:~/tvc-testbed ($(cat VERSION))"
