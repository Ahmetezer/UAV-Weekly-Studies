#!/usr/bin/env bash
# PX4 SITL (Gazebo Harmonic x500) ve GPS A->B otonom gorevini tek komutla baslatir.
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

pkill -f 'bin/px4' 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
sleep 1

cd ~/PX4-Autopilot
echo "PX4 + Gazebo baslatiliyor..."
make px4_sitl gz_x500 > /tmp/px4_gz.log 2>&1 &
PX4_PID=$!

trap "pkill -f 'bin/px4' 2>/dev/null || true; pkill -f 'gz sim' 2>/dev/null || true" EXIT

python3 "$SCRIPT_DIR/iha_gps_gorev.py" "$@"

echo ""
echo "Gorev tamamlandi! Gazebo penceresini inceleyebilirsiniz; kapatmak icin Ctrl+C yapin."
wait $PX4_PID
