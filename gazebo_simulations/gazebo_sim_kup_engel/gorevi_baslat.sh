#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-${HOME}/PX4-Autopilot}"
BUILD_DIR="${PX4_DIR}/build/px4_sitl_default"
# PX4 rcS bazi dosya aramalarinda PWD'yi tirnaklamaz. Yalnizca gecici
# runtime ve model kopyasi bosluksuz Linux yolunda tutulur. Kod/kayitlar
# kullanicinin secili dizininde kalir.
RUNTIME_ROOT="$(mktemp -d /tmp/iha_kup_engel.XXXXXX)"
cd "$SCRIPT_DIR"
command -v gz >/dev/null || { echo 'Gazebo gz komutu bulunamadi.'; exit 1; }
python3 -c 'import pymavlink' || { echo 'Kurulu Ubuntu Python ortaminda pymavlink bulunamadi.'; exit 1; }
test -x "$BUILD_DIR/bin/px4" || { echo 'Derlenmis PX4 SITL bulunamadi.'; exit 1; }
echo 'Onceki PX4/Gazebo simulasyonu kapatilip tek dron senaryosu acilacak.'
pkill -x px4 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
sleep 2
python3 senaryo.py --hazirla --px4 "$PX4_DIR" --cikti "$RUNTIME_ROOT/uretilen"
if [ -f "$BUILD_DIR/gz_env.sh" ]; then
  set +u; source "$BUILD_DIR/gz_env.sh"; set -u
elif [ -f "$BUILD_DIR/rootfs/gz_env.sh" ]; then
  set +u; source "$BUILD_DIR/rootfs/gz_env.sh"; set -u
fi
export GZ_SIM_RESOURCE_PATH="$RUNTIME_ROOT/uretilen/models:$PX4_DIR/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"
mkdir -p kayitlar "$RUNTIME_ROOT/runtime"
printf '%s\n' "$RUNTIME_ROOT" > kayitlar/runtime_son.txt
export GZ_PARTITION="ahmet_kup_engel"
echo 'Gazebo: turuncu 5 m kup, yesil kalkis, mavi hedef alani.'
gz sim -r "$RUNTIME_ROOT/uretilen/kup_engel.sdf" > kayitlar/gazebo_son.log 2>&1 &
GZ_PID=$!
PX4_PID=''
cleanup() {
  test -z "$PX4_PID" || kill "$PX4_PID" 2>/dev/null || true
  kill "$GZ_PID" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for ((i=0; i<45; i++)); do
  if gz service -l 2>/dev/null | grep -q '/world/kup_engel/create'; then break; fi
  kill -0 "$GZ_PID" 2>/dev/null || { tail -50 kayitlar/gazebo_son.log; exit 1; }
  sleep 1
done
gz service -l 2>/dev/null | grep -q '/world/kup_engel/create' || { echo 'Gazebo dunya servisi hazir olmadi.'; exit 1; }
(
  cd "$RUNTIME_ROOT/runtime"
  PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=kup_engel PX4_SYS_AUTOSTART=4001 \
  PX4_SIM_MODEL=gz_x500 PX4_GZ_MODEL_POSE='0,0,0,0,0,0' \
  PX4_GZ_FOLLOW_OFFSET_X=-14 PX4_GZ_FOLLOW_OFFSET_Y=-18 PX4_GZ_FOLLOW_OFFSET_Z=12 \
  "$BUILD_DIR/bin/px4" -i 0 -d "$BUILD_DIR/etc"
) > kayitlar/px4_son.log 2>&1 &
PX4_PID=$!
sleep 3
if ! kill -0 "$PX4_PID" 2>/dev/null; then
  echo 'PX4 baslatilamadi; dron olusturulmadi. Hata kaydi:'
  tail -60 kayitlar/px4_son.log
  echo 'Devam etmek icin Enter tusuna basin.'
  read -r _ || true
  exit 1
fi
set +e
python3 -u senaryo.py 2>&1 | tee kayitlar/gorev_son.log
RESULT=${PIPESTATUS[0]}
set -e
echo "Gorev cikis kodu: $RESULT. Ayrintilar kayitlar klasorunde."
echo 'Gazebo acik kalacak. Kapatmak icin bu pencerede Enter tusuna basin.'
read -r _ || true
exit "$RESULT"
