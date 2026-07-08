#!/usr/bin/env sh
set -u

probe_case() {
  width="$1"
  height="$2"
  fps="$3"
  echo "== camera ${width}x${height}@${fps} =="
  python3 - "$width" "$height" "$fps" <<'PY'
import sys
from maix import camera

width = int(sys.argv[1])
height = int(sys.argv[2])
fps = float(sys.argv[3])

print("devices:", camera.list_devices())
try:
    print("device_name:", camera.get_device_name())
except Exception as exc:
    print("device_name failed:", exc)
try:
    print("sensor_size:", camera.get_sensor_size())
except Exception as exc:
    print("sensor_size failed:", exc)

try:
    cam = camera.Camera(width, height, fps=fps, buff_num=1)
except TypeError:
    cam = camera.Camera(width, height, fps=fps)
try:
    cam.skip_frames(3)
except Exception as exc:
    print("skip_frames failed:", exc)
for index in range(3):
    img = cam.read()
    if img is None:
        raise RuntimeError("read returned None")
    w = img.width() if callable(getattr(img, "width", None)) else getattr(img, "width", "?")
    h = img.height() if callable(getattr(img, "height", None)) else getattr(img, "height", "?")
    fmt = img.format() if callable(getattr(img, "format", None)) else getattr(img, "format", "?")
    print("frame", index, "size", w, h, "format", fmt)
PY
  status="$?"
  echo "exit=${status}"
  echo
  return "$status"
}

probe_case 320 240 30 || true
probe_case 640 480 30 || true
probe_case 1280 720 30 || true
