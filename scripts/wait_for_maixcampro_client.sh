#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
RK_USB_IP="${RK_USB_IP:-10.103.141.100}"
BRIDGE_PORT="${BRIDGE_PORT:-9100}"
MAIX_INSTALLER_URL="${MAIX_INSTALLER_URL:-http://${RK_USB_IP}:18080/install_maixcampro_from_rk.sh}"
VISION_TOPIC="${VISION_TOPIC:-/vision/detections}"
TARGET_TOPIC="${TARGET_TOPIC:-/vision/target}"
STATUS_TOPIC="${STATUS_TOPIC:-/vision/bridge_status}"
TIMEOUT_SECONDS="${TIMEOUT_SECONDS:-60}"
INTERVAL_SECONDS="${INTERVAL_SECONDS:-1}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-2}"
REQUIRE_NONEMPTY="${REQUIRE_NONEMPTY:-0}"
WRITE_RECORD="${WRITE_RECORD:-1}"

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u

section() {
  printf '\n== %s ==\n' "$1"
}

ping_maix() {
  ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1
}

bridge_listening() {
  ss -ltn 2>/dev/null | grep -q ":$BRIDGE_PORT"
}

bridge_established() {
  ss -tn 2>/dev/null | grep -q "ESTAB.*:$BRIDGE_PORT"
}

topic_exists() {
  rostopic list 2>/dev/null | grep -qx "$1"
}

sample_topic() {
  local topic="$1"
  local seconds="$2"
  local require_nonempty="$3"

  python3 - "$topic" "$seconds" "$require_nonempty" <<'PY'
import sys
import time

import rospy
from rt_robot_msgs.msg import VisionDetections

topic = sys.argv[1]
seconds = float(sys.argv[2])
require_nonempty = sys.argv[3] == "1"

messages = 0
nonempty = 0
labels = {}


def on_msg(msg):
    global messages, nonempty
    messages += 1
    if msg.detections:
        nonempty += 1
    for det in msg.detections:
        label = det.label.strip() or "<empty>"
        labels[label] = labels.get(label, 0) + 1


rospy.init_node("maixcampro_wait_sample", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, VisionDetections, on_msg, queue_size=10)

deadline = time.time() + seconds
while time.time() < deadline and not rospy.is_shutdown():
    if messages > 0 and (not require_nonempty or nonempty > 0):
        break
    time.sleep(0.05)

print("sample_topic=%s messages=%d nonempty=%d labels=%s" % (
    topic, messages, nonempty, ",".join("%s:%s" % item for item in sorted(labels.items())) or "none"
))

if messages == 0:
    sys.exit(2)
if require_nonempty and nonempty == 0:
    sys.exit(3)
PY
}

write_success_record() {
  local output
  output="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_maixcampro_client_connected.md"
  mkdir -p "$(dirname "$output")"
  {
    echo "# MaixCAM Pro Client Connection"
    echo
    echo "- Generated: $(date -Is)"
    echo "- MaixCAM IP: \`$MAIX_IP\`"
    echo "- RK USB IP: \`$RK_USB_IP\`"
    echo "- Bridge port: \`$BRIDGE_PORT\`"
    echo "- Vision topic: \`$VISION_TOPIC\`"
    echo
    echo "## TCP State"
    echo
    ss -ltnp 2>/dev/null | grep ":$BRIDGE_PORT" || true
    ss -tnp 2>/dev/null | grep ":$BRIDGE_PORT" || true
    echo
    echo "## Detection Sample"
    echo
    DURATION=5 TOPIC="$VISION_TOPIC" OUTPUT="$output.tmp" "$PROJECT_ROOT/scripts/record_vision_detection_samples.sh" 2>&1 || true
    echo
    if [ -f "$output.tmp" ]; then
      sed -n '1,120p' "$output.tmp"
      rm -f "$output.tmp"
    fi
  } > "$output"
  echo "record: $output"
}

echo "Waiting for MaixCAM Pro client"
echo "PROJECT_ROOT=$PROJECT_ROOT"
echo "MAIX_IP=$MAIX_IP RK_USB_IP=$RK_USB_IP BRIDGE_PORT=$BRIDGE_PORT"
echo "TIMEOUT_SECONDS=$TIMEOUT_SECONDS SAMPLE_SECONDS=$SAMPLE_SECONDS REQUIRE_NONEMPTY=$REQUIRE_NONEMPTY"

section "Initial State"
ip -br addr 2>/dev/null | grep -E "(${RK_USB_IP}|usb|enx|eth0)" || true
if ping_maix; then
  echo "ping $MAIX_IP: ok"
else
  echo "ping $MAIX_IP: failed"
fi
if bridge_listening; then
  echo "bridge port $BRIDGE_PORT: listening"
else
  echo "bridge port $BRIDGE_PORT: not listening"
fi
if topic_exists "$VISION_TOPIC"; then
  echo "vision topic exists: $VISION_TOPIC"
else
  echo "vision topic missing: $VISION_TOPIC"
fi
if topic_exists "$STATUS_TOPIC"; then
  echo "bridge status topic exists: $STATUS_TOPIC"
  timeout 2 rostopic echo -n 1 "$STATUS_TOPIC" 2>/dev/null || true
else
  echo "bridge status topic missing: $STATUS_TOPIC"
fi

deadline=$((SECONDS + TIMEOUT_SECONDS))
while [ "$SECONDS" -le "$deadline" ]; do
  if ! ping_maix; then
    sleep "$INTERVAL_SECONDS"
    continue
  fi
  if ! bridge_listening; then
    sleep "$INTERVAL_SECONDS"
    continue
  fi

  if bridge_established; then
    section "TCP Client Connected"
    ss -tnp 2>/dev/null | grep ":$BRIDGE_PORT" || true
  fi

  if topic_exists "$VISION_TOPIC" && sample_topic "$VISION_TOPIC" "$SAMPLE_SECONDS" "$REQUIRE_NONEMPTY"; then
    section "Vision Sample Received"
    sample_topic "$VISION_TOPIC" "$SAMPLE_SECONDS" "$REQUIRE_NONEMPTY" || true
    if topic_exists "$TARGET_TOPIC"; then
      sample_topic "$TARGET_TOPIC" "$SAMPLE_SECONDS" 0 || true
    fi
    if [ "$WRITE_RECORD" = "1" ]; then
      write_success_record
    fi
    echo
    echo "Next commands:"
    echo "  DURATION=10 ./scripts/record_vision_detection_samples.sh"
    echo "  ./scripts/set_vision_target_labels.sh <detected_label>"
    exit 0
  fi

  sleep "$INTERVAL_SECONDS"
done

section "Timeout"
echo "No MaixCAM detection sample was received within ${TIMEOUT_SECONDS}s."
echo
echo "TCP state:"
ss -ltnp 2>/dev/null | grep ":$BRIDGE_PORT" || echo "bridge port $BRIDGE_PORT is not listening"
ss -tnp 2>/dev/null | grep ":$BRIDGE_PORT" || true
echo
echo "Run on MaixCAM Pro after the client files are copied:"
echo "  cd /root/rt_robot_maixcampro"
echo "  ./scripts/probe_camera.sh"
echo "  ./scripts/start_usb_real_client.sh"
echo
echo "If the client files are not on MaixCAM yet, run this on MaixCAM Pro:"
echo "  wget -O - ${MAIX_INSTALLER_URL} | sh"
echo "If wget streaming is unsupported:"
echo "  curl -L ${MAIX_INSTALLER_URL} | sh"
echo
echo "Then rerun on RK:"
echo "  TIMEOUT_SECONDS=60 ./scripts/wait_for_maixcampro_client.sh"
exit 2
