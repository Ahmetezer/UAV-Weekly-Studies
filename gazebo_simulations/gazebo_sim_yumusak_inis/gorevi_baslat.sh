#!/usr/bin/env bash
# Kod ve kayitlar kullanicinin klasorunde; PX4 runtime'i bosluksuz /tmp yolunda.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-${HOME}/PX4-Autopilot}"
BUILD_DIR="$PX4_DIR/build/px4_sitl_default"
cd "$SCRIPT_DIR"
command -v gz >/dev/null || { echo 'Gazebo gz komutu bulunamadi.'; exit 1; }
python3 -c 'import pymavlink' || { echo 'Ubuntu python3 ortaminda pymavlink yok.'; exit 1; }
test -x "$BUILD_DIR/bin/px4" || { echo 'Derlenmis PX4 SITL bulunamadi.'; exit 1; }
echo 'Onceki PX4/Gazebo simulasyonu kapatilip yumusak inis senaryosu acilacak.'
pkill -x px4 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
sleep 2
RUNTIME_ROOT="$(mktemp -d /tmp/iha_yumusak_inis.XXXXXX)"
mkdir -p kayitlar "$RUNTIME_ROOT/runtime"
printf '%s\n' "$RUNTIME_ROOT" > kayitlar/runtime_son.txt
python3 yumusak_inis.py --hazirla --px4 "$PX4_DIR" --cikti "$RUNTIME_ROOT/uretilen"
if [ -f "$BUILD_DIR/gz_env.sh" ]; then
  set +u; source "$BUILD_DIR/gz_env.sh"; set -u
elif [ -f "$BUILD_DIR/rootfs/gz_env.sh" ]; then
  set +u; source "$BUILD_DIR/rootfs/gz_env.sh"; set -u
else
  echo 'UYARI: gz_env.sh bulunamadi; Gazebo plugin yollarini kontrol edin.'
fi
export GZ_SIM_RESOURCE_PATH="$RUNTIME_ROOT/uretilen/models:$PX4_DIR/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_PARTITION='ahmet_yumusak_inis'
gz sim -r "$RUNTIME_ROOT/uretilen/yumusak_inis.sdf" > kayitlar/gazebo_son.log 2>&1 &
GZ_PID=$!
PX4_PID=''
cleanup() {
  test -z "$PX4_PID" || kill "$PX4_PID" 2>/dev/null || true
  kill "$GZ_PID" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for ((i=0; i<45; i++)); do
  if gz service -l 2>/dev/null | grep -q '/world/yumusak_inis/create'; then break; fi
  kill -0 "$GZ_PID" 2>/dev/null || { tail -60 kayitlar/gazebo_son.log; exit 1; }
  sleep 1
done
gz service -l 2>/dev/null | grep -q '/world/yumusak_inis/create' || {
  echo 'Gazebo dunyasi hazir olmadi.'; tail -60 kayitlar/gazebo_son.log; exit 1;
}
(
  cd "$RUNTIME_ROOT/runtime"
  PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=yumusak_inis PX4_SYS_AUTOSTART=4001 \
  PX4_SIM_MODEL=gz_x500 PX4_GZ_MODEL_POSE='0,0,0,0,0,0' \
  PX4_GZ_FOLLOW_OFFSET_X=-10 PX4_GZ_FOLLOW_OFFSET_Y=-12 PX4_GZ_FOLLOW_OFFSET_Z=6 \
  "$BUILD_DIR/bin/px4" -i 0 -d "$BUILD_DIR/etc"
) > kayitlar/px4_son.log 2>&1 &
PX4_PID=$!
export IHA_PX4_PID="$PX4_PID"
sleep 3
kill -0 "$PX4_PID" 2>/dev/null || {
  echo 'PX4 baslatilamadi; yalnizca dunya gorunmesi normaldir. PX4 hata kaydi:'
  tail -60 kayitlar/px4_son.log; exit 1;
}
set +e
python3 -u yumusak_inis.py "$@" 2>&1 | tee kayitlar/gorev_son.log
RESULT=${PIPESTATUS[0]}
set -e
echo "Gorev cikis kodu=$RESULT (0=olcutler saglandi, 1=hata, 2=ucus bitti ama olcutler saglanmadi)."
echo 'Gazebo acik kalacak. Kapatmak icin bu pencerede Enter tusuna basin.'
read -r _ || true
exit "$RESULT"
