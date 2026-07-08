# MaixCamPro Result Protocol

Default transport: JSON Lines over TCP or serial. One JSON object per line.

## Detection message

```json
{"type":"detection","stamp":1710000000.123,"frame_id":"maixcampro","detections":[{"label":"target","score":0.92,"bbox":[120,80,64,48]}]}
```

Fields:

- `type`: must be `detection`.
- `stamp`: MaixCamPro timestamp in seconds; RK may replace it with ROS time if absent.
- `frame_id`: source camera frame.
- `detections`: list of detected objects.
- `bbox`: `[x, y, width, height]` in image pixels.

RK publishes parsed results on `/vision/detections`.
