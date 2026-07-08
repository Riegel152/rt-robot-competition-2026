#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
RK_USB_IP="${RK_USB_IP:-10.103.141.100}"
VISION_TOPIC="${VISION_TOPIC:-/vision/detections}"
MAIX_INSTALLER_URL="${MAIX_INSTALLER_URL:-http://${RK_USB_IP}:18080/install_maixcampro_from_rk.sh}"

source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null

echo "== USB network =="
ip -br addr | grep -E "(${RK_USB_IP}|usb|enx)" || true
ip route | grep "${RK_USB_IP%.*}.0/24" || true

echo
echo "== MaixCAM reachability =="
if ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1; then
  echo "ping $MAIX_IP: ok"
else
  echo "ping $MAIX_IP: failed"
fi

echo
echo "== RK bridge =="
ss -lntp | grep ':9100' || echo "port 9100 is not listening"
ss -antp | grep ':9100' || true

echo
echo "== ROS topics =="
timeout 3 rostopic list 2>&1 || true

echo
echo "== Latest detection =="
timeout 5 rostopic echo -n 1 "$VISION_TOPIC" 2>&1 || true

echo
echo "== MaixCAM client install hint =="
echo "If /vision/detections has no sample, run on MaixCAM Pro:"
echo "  wget -O - ${MAIX_INSTALLER_URL} | sh"
echo "Then verify on RK:"
echo "  TIMEOUT_SECONDS=60 ./scripts/wait_for_maixcampro_client.sh"
