#!/usr/bin/env bash
# PX4 SITL + Gazebo Harmonic icinde 2 adet gz_x500 dron baslatir
# ve telemetri paylasimli GPS A->B formasyon gorevini calistirir.
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${HOME}/PX4-Autopilot"
BUILD_DIR="${PX4_DIR}/build/px4_sitl_default"

pkill -f 'bin/px4' 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
sleep 1

mkdir -p "${BUILD_DIR}/instance_0" "${BUILD_DIR}/instance_1"

echo "[1/3] Dron-1 (Lider, sysid=1, port 14540) ve Gazebo baslatiliyor..."
(
  cd "${BUILD_DIR}/instance_0"
  PX4_SYS_AUTOSTART=4001 \
  PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_FOLLOW_OFFSET_X=-8.0 \
  PX4_GZ_FOLLOW_OFFSET_Y=-7.0 \
  PX4_GZ_FOLLOW_OFFSET_Z=6.0 \
  "${BUILD_DIR}/bin/px4" -i 0 -d "${BUILD_DIR}/etc" > /tmp/px4_dron1.log 2>&1
) &
PID1=$!

# Gazebo dunyasinin hazir olmasini bekle
sleep 8

echo "[2/3] Dron-2 (Takipci, sysid=2, port 14541) sahneye ekleniyor (0,-6 m)..."
(
  cd "${BUILD_DIR}/instance_1"
  PX4_GZ_STANDALONE=1 \
  PX4_SYS_AUTOSTART=4001 \
  PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_MODEL_POSE="0,-6" \
  PX4_GZ_NO_FOLLOW=1 \
  "${BUILD_DIR}/bin/px4" -i 1 -d "${BUILD_DIR}/etc" > /tmp/px4_dron2.log 2>&1
) &
PID2=$!

trap "pkill -f 'bin/px4' 2>/dev/null || true; pkill -f 'gz sim' 2>/dev/null || true" EXIT

echo "[3/3] Iki dronlu GPS otonom formasyon gorevi baslatiliyor..."
python3 "${SCRIPT_DIR}/iki_dron_gps_gorev.py" "$@"

echo ""
echo "Gorev tamamlandi! Gazebo acik kalacak; kapatmak icin Ctrl+C yapabilirsiniz."
wait $PID1 $PID2
