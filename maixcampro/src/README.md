# MaixCamPro Source

`main.py` is the MaixCamPro-side entrypoint.

It supports:

- `mock` camera and fixed detections for communication smoke tests.
- Maix camera input for real GC4653 camera bring-up.
- YOLO `.mud` detector backends for real object detection.
- JSON Lines output to the RK bridge.

Use `--mode loop` for continuous output during longer debug sessions. For the
current real USB path, prefer `../scripts/start_usb_real_client.sh` on the
MaixCAM Pro after the RK bridge is listening.
