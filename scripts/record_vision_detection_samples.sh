#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
TOPIC="${TOPIC:-/vision/detections}"
DURATION="${DURATION:-10}"
OUTPUT="${OUTPUT:-}"

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null
set -u

if [ -z "$OUTPUT" ]; then
  mkdir -p "$PROJECT_ROOT/docs/03_test_records"
  OUTPUT="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_vision_detection_samples.md"
fi

python3 - "$TOPIC" "$DURATION" "$OUTPUT" <<'PY'
import collections
import sys
import time
from datetime import datetime, timezone

import rospy
from rt_robot_msgs.msg import VisionDetections

topic = sys.argv[1]
duration = float(sys.argv[2])
output = sys.argv[3]

messages = 0
nonempty_messages = 0
total_detections = 0
labels = collections.defaultdict(lambda: {
    "count": 0,
    "max_score": 0.0,
    "max_area": 0,
    "example_bbox": None,
})
last_stamp = None


def on_msg(msg):
    global messages, nonempty_messages, total_detections, last_stamp
    messages += 1
    last_stamp = msg.header.stamp.to_sec() if msg.header.stamp else None
    if msg.detections:
        nonempty_messages += 1
    for det in msg.detections:
        total_detections += 1
        label = det.label.strip() or "<empty>"
        area = max(0, det.width) * max(0, det.height)
        item = labels[label]
        item["count"] += 1
        if det.score > item["max_score"]:
            item["max_score"] = float(det.score)
            item["example_bbox"] = [int(det.x), int(det.y), int(det.width), int(det.height)]
        if area > item["max_area"]:
            item["max_area"] = int(area)


rospy.init_node("vision_detection_sampler", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, VisionDetections, on_msg, queue_size=20)

deadline = time.time() + duration
while time.time() < deadline and not rospy.is_shutdown():
    time.sleep(0.05)

now = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")
lines = []
lines.append("# Vision Detection Samples")
lines.append("")
lines.append(f"Generated: {now}")
lines.append("")
lines.append("Config:")
lines.append("")
lines.append(f"- Topic: `{topic}`")
lines.append(f"- Duration: `{duration:.1f}s`")
lines.append("")
lines.append("Summary:")
lines.append("")
lines.append(f"- Messages: `{messages}`")
lines.append(f"- Nonempty messages: `{nonempty_messages}`")
lines.append(f"- Total detections: `{total_detections}`")
if last_stamp is not None:
    lines.append(f"- Last ROS stamp: `{last_stamp:.3f}`")
lines.append("")

if labels:
    lines.append("Labels:")
    lines.append("")
    lines.append("| Label | Count | Max Score | Max Area | Example BBox `[x,y,w,h]` |")
    lines.append("|---|---:|---:|---:|---|")
    for label, item in sorted(labels.items(), key=lambda pair: (-pair[1]["count"], pair[0])):
        bbox = item["example_bbox"] if item["example_bbox"] is not None else []
        lines.append(
            f"| `{label}` | {item['count']} | {item['max_score']:.3f} | {item['max_area']} | `{bbox}` |"
        )
else:
    lines.append("Labels:")
    lines.append("")
    lines.append("- No labels were detected during this sample window.")

with open(output, "w", encoding="utf-8") as f:
    f.write("\n".join(lines) + "\n")

print(f"VISION_SAMPLE_MESSAGES={messages}")
print(f"VISION_SAMPLE_NONEMPTY={nonempty_messages}")
print(f"VISION_SAMPLE_DETECTIONS={total_detections}")
print(f"VISION_SAMPLE_OUTPUT={output}")

if messages == 0:
    sys.exit(2)
PY
