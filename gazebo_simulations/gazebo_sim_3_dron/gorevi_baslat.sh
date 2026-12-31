#!/usr/bin/env bash
# PX4 SITL + Gazebo Harmonic icinde 3 adet gz_x500 dron baslatir
# ve ruzgarli havada ucgen -> dikey -> yatay formasyon gecisli gorevi calistirir.
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${HOME}/PX4-Autopilot"
BUILD_DIR="${PX4_DIR}/build/px4_sitl_default"

pkill -f 'bin/px4' 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
sleep 1

mkdir -p "${BUILD_DIR}/instance_0" "${BUILD_DIR}/instance_1" "${BUILD_DIR}/instance_2"

echo "[1/4] Dron-1 (sysid=1, port 14540) ve Gazebo baslatiliyor..."
(
  cd "${BUILD_DIR}/instance_0"
  PX4_SYS_AUTOSTART=4001 \
  PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_FOLLOW_OFFSET_X=-12.0 \
  PX4_GZ_FOLLOW_OFFSET_Y=-10.0 \
  PX4_GZ_FOLLOW_OFFSET_Z=8.0 \
  "${BUILD_DIR}/bin/px4" -i 0 -d "${BUILD_DIR}/etc" > /tmp/px4_dron1.log 2>&1
) &
PID1=$!

sleep 9

echo "[2/4] Dron-2 (sysid=2, port 14541) sahneye ekleniyor (-5,-5 m)..."
(
  cd "${BUILD_DIR}/instance_1"
  PX4_GZ_STANDALONE=1 \
  PX4_SYS_AUTOSTART=4001 \
  PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_MODEL_POSE="-5,-5" \
  PX4_GZ_NO_FOLLOW=1 \
  "${BUILD_DIR}/bin/px4" -i 1 -d "${BUILD_DIR}/etc" > /tmp/px4_dron2.log 2>&1
) &
PID2=$!

sleep 2

echo "[3/4] Dron-3 (sysid=3, port 14542) sahneye ekleniyor (-5,5 m)..."
(
  cd "${BUILD_DIR}/instance_2"
  PX4_GZ_STANDALONE=1 \
  PX4_SYS_AUTOSTART=4001 \
  PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_MODEL_POSE="-5,5" \
  PX4_GZ_NO_FOLLOW=1 \
  "${BUILD_DIR}/bin/px4" -i 2 -d "${BUILD_DIR}/etc" > /tmp/px4_dron3.log 2>&1
) &
PID3=$!

trap "pkill -f 'bin/px4' 2>/dev/null || true; pkill -f 'gz sim' 2>/dev/null || true" EXIT

echo "[4/4] Ruzgarli 3 dron formasyon gorevi baslatiliyor..."
python3 "${SCRIPT_DIR}/uc_dron_ruzgar_formasyon.py" "$@"

echo ""
echo "Gorev tamamlandi! Gazebo acik kalacak; kapatmak icin Ctrl+C yapabilirsiniz."
wait $PID1 $PID2 $PID3
