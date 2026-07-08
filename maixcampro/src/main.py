#!/usr/bin/env python3
import argparse
import json
import os
import socket
import time


DEFAULT_PAYLOAD = {
    'label': 'target',
    'score': 0.92,
    'bbox': [120, 80, 64, 48],
}


def now():
    return time.time()


def log(message):
    print('[%s] %s' % (time.strftime('%H:%M:%S'), message), flush=True)


def default_config_path():
    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, 'configs', 'maixcampro_example.json')


def load_config(path):
    config = {
        'device': 'MaixCamPro',
        'transport': 'tcp_client',
        'rk_host': '192.168.2.62',
        'rk_port': 9100,
        'frame_id': 'maixcampro',
        'camera_backend': 'auto',
        'camera_width': 640,
        'camera_height': 480,
        'camera_fps': 30,
        'camera_buff_num': 3,
        'warmup_frames': 30,
        'publish_hz': 2.0,
        'mode': 'smoke',
        'detector_backend': 'fixed',
        'model_type': 'auto',
        'model_path': 'auto',
        'model_candidates': [
            '/root/models/yolov5s.mud',
            '/root/models/yolov8n.mud',
            '/root/models/yolo11n.mud',
            '/root/models/yolo26n.mud',
        ],
        'confidence_threshold': 0.5,
        'iou_threshold': 0.45,
        'label': DEFAULT_PAYLOAD['label'],
        'score': DEFAULT_PAYLOAD['score'],
        'bbox': DEFAULT_PAYLOAD['bbox'][:],
    }
    if path and os.path.exists(path):
        with open(path, 'r', encoding='utf-8') as handle:
            data = json.load(handle)
        if isinstance(data, dict):
            config.update(data)
    return config


def parse_args():
    parser = argparse.ArgumentParser(description='MaixCamPro reference client.')
    parser.add_argument('--config', default=default_config_path())
    parser.add_argument('--host')
    parser.add_argument('--port', type=int)
    parser.add_argument('--frame-id')
    parser.add_argument('--mode', choices=['smoke', 'loop'])
    parser.add_argument('--publish-hz', type=float)
    parser.add_argument('--camera-backend', choices=['auto', 'maix', 'opencv', 'mock'])
    parser.add_argument('--camera-width', type=int)
    parser.add_argument('--camera-height', type=int)
    parser.add_argument('--camera-fps', type=float)
    parser.add_argument('--camera-buff-num', type=int)
    parser.add_argument('--warmup-frames', type=int)
    parser.add_argument('--detector-backend', choices=['auto', 'fixed', 'none', 'yolo'])
    parser.add_argument('--model-type', choices=['auto', 'yolov5', 'yolov8', 'yolo11', 'yolo26'])
    parser.add_argument('--model-path')
    parser.add_argument('--confidence-threshold', type=float)
    parser.add_argument('--iou-threshold', type=float)
    parser.add_argument('--label')
    parser.add_argument('--score', type=float)
    parser.add_argument('--bbox', nargs=4, type=int, metavar=('X', 'Y', 'W', 'H'))
    return parser.parse_args()


def merge_config(args):
    config = load_config(args.config)
    overrides = {
        'rk_host': args.host,
        'rk_port': args.port,
        'frame_id': args.frame_id,
        'mode': args.mode,
        'publish_hz': args.publish_hz,
        'camera_backend': args.camera_backend,
        'camera_width': args.camera_width,
        'camera_height': args.camera_height,
        'camera_fps': args.camera_fps,
        'camera_buff_num': args.camera_buff_num,
        'warmup_frames': args.warmup_frames,
        'detector_backend': args.detector_backend,
        'model_type': args.model_type,
        'model_path': args.model_path,
        'confidence_threshold': args.confidence_threshold,
        'iou_threshold': args.iou_threshold,
        'label': args.label,
        'score': args.score,
        'bbox': args.bbox,
    }
    for key, value in overrides.items():
        if value is not None:
            config[key] = value
    return config


def open_maix_camera(config, camera_format=None):
    from maix import camera

    width = int(config.get('camera_width', 640))
    height = int(config.get('camera_height', 480))
    fps = float(config.get('camera_fps', 30))
    buff_num = int(config.get('camera_buff_num', 3))
    try:
        log('maix camera devices=%s' % camera.list_devices())
    except Exception as exc:
        log('maix camera list_devices skipped: %s' % exc)
    try:
        log('maix camera device_name=%s' % camera.get_device_name())
    except Exception as exc:
        log('maix camera get_device_name skipped: %s' % exc)
    try:
        if camera_format is None:
            cam = camera.Camera(width, height, fps=fps, buff_num=buff_num)
        else:
            cam = camera.Camera(width, height, camera_format, fps=fps, buff_num=buff_num)
    except TypeError:
        if camera_format is None:
            cam = camera.Camera(width, height, fps=fps)
        else:
            cam = camera.Camera(width, height, camera_format, fps=fps)
    warmup = int(config.get('warmup_frames', 30))
    if warmup > 0:
        try:
            cam.skip_frames(warmup)
        except Exception as exc:
            log('camera warmup skipped: %s' % exc)
    return cam, 'maix'


def open_opencv_camera(config):
    import cv2

    index = int(config.get('camera_index', 0))
    width = int(config.get('camera_width', 640))
    height = int(config.get('camera_height', 480))
    fps = float(config.get('camera_fps', 30))
    cap = cv2.VideoCapture(index)
    if width > 0:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    if height > 0:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if fps > 0:
        cap.set(cv2.CAP_PROP_FPS, fps)
    if not cap.isOpened():
        raise RuntimeError('OpenCV camera %s did not open' % index)
    return cap, 'opencv'


class MockCamera:
    def __init__(self, width, height, fps):
        self._width = width
        self._height = height
        self._fps = max(1.0, float(fps))
        self._last = now()

    def read(self):
        interval = 1.0 / self._fps
        elapsed = now() - self._last
        if elapsed < interval:
            time.sleep(interval - elapsed)
        self._last = now()
        return {'width': self._width, 'height': self._height}

    def close(self):
        return None


def open_camera(config, camera_format=None):
    backend = str(config.get('camera_backend', 'auto'))
    if backend in ('auto', 'maix'):
        try:
            return open_maix_camera(config, camera_format=camera_format)
        except Exception as exc:
            if backend == 'maix':
                raise
            log('maix camera unavailable: %s' % exc)
    if backend in ('auto', 'opencv'):
        try:
            return open_opencv_camera(config)
        except Exception as exc:
            if backend == 'opencv':
                raise
            log('opencv camera unavailable: %s' % exc)
    width = int(config.get('camera_width', 640))
    height = int(config.get('camera_height', 480))
    fps = float(config.get('camera_fps', 30))
    log('falling back to mock camera source')
    return MockCamera(width, height, fps), 'mock'


def close_camera(camera_source):
    if camera_source is None:
        return
    if hasattr(camera_source, 'release'):
        try:
            camera_source.release()
            return
        except Exception:
            pass
    if hasattr(camera_source, 'close'):
        try:
            camera_source.close()
        except Exception:
            pass


def frame_dimensions(frame, default_width, default_height):
    if frame is None:
        return default_width, default_height
    if isinstance(frame, dict):
        return int(frame.get('width', default_width)), int(frame.get('height', default_height))
    if hasattr(frame, 'width') and hasattr(frame, 'height'):
        try:
            width = frame.width() if callable(frame.width) else frame.width
            height = frame.height() if callable(frame.height) else frame.height
            return int(width), int(height)
        except Exception:
            pass
    if hasattr(frame, 'shape'):
        try:
            height, width = frame.shape[:2]
            return int(width), int(height)
        except Exception:
            pass
    return default_width, default_height


class FixedDetector:
    name = 'fixed'

    def __init__(self, config):
        self._config = config

    def camera_width(self):
        return None

    def camera_height(self):
        return None

    def camera_format(self):
        return None

    def detect(self, frame):
        bbox = self._config.get('bbox', DEFAULT_PAYLOAD['bbox'])
        if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
            bbox = DEFAULT_PAYLOAD['bbox']
        return [
            {
                'label': str(self._config.get('label', DEFAULT_PAYLOAD['label'])),
                'score': float(self._config.get('score', DEFAULT_PAYLOAD['score'])),
                'bbox': [int(bbox[0]), int(bbox[1]), int(bbox[2]), int(bbox[3])],
            }
        ]


class LazyYoloDetector:
    name = 'yolo'

    def __init__(self, config):
        self._config = config
        self._detector = None
        self._model_path = None
        self._model_type = None
        self._conf = float(config.get('confidence_threshold', 0.5))
        self._iou = float(config.get('iou_threshold', 0.45))

    def camera_width(self):
        return None

    def camera_height(self):
        return None

    def camera_format(self):
        return None

    def _ensure_detector(self):
        if self._detector is not None:
            return
        from maix import nn

        self._model_path = _select_model_path(self._config)
        self._model_type = _infer_model_type(self._config, self._model_path)
        detector_classes = {
            'yolov5': 'YOLOv5',
            'yolov8': 'YOLOv8',
            'yolo11': 'YOLO11',
            'yolo26': 'YOLO26',
        }
        class_name = detector_classes.get(self._model_type)
        detector_class = getattr(nn, class_name, None) if class_name else None
        if detector_class is None:
            raise RuntimeError('MaixPy nn.%s is unavailable' % class_name)
        dual_buff = bool(self._config.get('dual_buff', False))
        self._detector = detector_class(model=self._model_path, dual_buff=dual_buff)
        log('loaded %s detector model=%s input=%sx%s dual_buff=%s' %
            (self._model_type, self._model_path,
             self._detector.input_width(), self._detector.input_height(), dual_buff))

    def detect(self, frame):
        self._ensure_detector()
        objs = self._detector.detect(frame, conf_th=self._conf, iou_th=self._iou)
        labels = getattr(self._detector, 'labels', [])
        detections = []
        for obj in objs:
            class_id = int(getattr(obj, 'class_id', -1))
            if labels and 0 <= class_id < len(labels):
                label = str(labels[class_id])
            else:
                label = str(class_id)
            detections.append({
                'label': label,
                'score': float(getattr(obj, 'score', 0.0)),
                'bbox': [
                    int(getattr(obj, 'x', 0)),
                    int(getattr(obj, 'y', 0)),
                    int(getattr(obj, 'w', 0)),
                    int(getattr(obj, 'h', 0)),
                ],
            })
        return detections


class NullDetector:
    name = 'none'

    def camera_width(self):
        return None

    def camera_height(self):
        return None

    def camera_format(self):
        return None

    def detect(self, frame):
        return []


def _candidate_model_paths(config):
    model_path = str(config.get('model_path', 'auto'))
    if model_path and model_path != 'auto':
        return [model_path]
    candidates = config.get('model_candidates')
    if isinstance(candidates, list) and candidates:
        return [str(path) for path in candidates]
    return [
        '/root/models/yolov5s.mud',
        '/root/models/yolov8n.mud',
        '/root/models/yolo11n.mud',
        '/root/models/yolo26n.mud',
    ]


def _select_model_path(config):
    for path in _candidate_model_paths(config):
        if os.path.exists(path):
            return path
    raise RuntimeError('no YOLO model found in %s' % _candidate_model_paths(config))


def _infer_model_type(config, model_path):
    model_type = str(config.get('model_type', 'auto')).lower()
    if model_type != 'auto':
        return model_type
    lower = os.path.basename(model_path).lower()
    if 'yolo26' in lower:
        return 'yolo26'
    if 'yolo11' in lower:
        return 'yolo11'
    if 'yolov8' in lower or 'yolo8' in lower:
        return 'yolov8'
    return 'yolov5'


class MaixYoloDetector:
    name = 'yolo'

    def __init__(self, config):
        from maix import nn

        self._model_path = _select_model_path(config)
        self._model_type = _infer_model_type(config, self._model_path)
        detector_classes = {
            'yolov5': 'YOLOv5',
            'yolov8': 'YOLOv8',
            'yolo11': 'YOLO11',
            'yolo26': 'YOLO26',
        }
        class_name = detector_classes.get(self._model_type)
        detector_class = getattr(nn, class_name, None) if class_name else None
        if detector_class is None:
            raise RuntimeError('MaixPy nn.%s is unavailable' % class_name)
        dual_buff = bool(config.get('dual_buff', False))
        self._detector = detector_class(model=self._model_path, dual_buff=dual_buff)
        self._conf = float(config.get('confidence_threshold', 0.5))
        self._iou = float(config.get('iou_threshold', 0.45))
        log('loaded %s detector model=%s dual_buff=%s' %
            (self._model_type, self._model_path, dual_buff))

    def camera_width(self):
        return int(self._detector.input_width())

    def camera_height(self):
        return int(self._detector.input_height())

    def camera_format(self):
        return self._detector.input_format()

    def detect(self, frame):
        objs = self._detector.detect(frame, conf_th=self._conf, iou_th=self._iou)
        labels = getattr(self._detector, 'labels', [])
        detections = []
        for obj in objs:
            class_id = int(getattr(obj, 'class_id', -1))
            if labels and 0 <= class_id < len(labels):
                label = str(labels[class_id])
            else:
                label = str(class_id)
            detections.append({
                'label': label,
                'score': float(getattr(obj, 'score', 0.0)),
                'bbox': [
                    int(getattr(obj, 'x', 0)),
                    int(getattr(obj, 'y', 0)),
                    int(getattr(obj, 'w', 0)),
                    int(getattr(obj, 'h', 0)),
                ],
            })
        return detections


def open_detector(config):
    backend = str(config.get('detector_backend', 'fixed')).lower()
    if backend in ('none', 'off', 'disabled'):
        return NullDetector()
    if backend == 'fixed':
        return FixedDetector(config)
    if backend in ('auto', 'yolo'):
        return LazyYoloDetector(config)
    raise RuntimeError('unsupported detector backend: %s' % backend)


def apply_detector_camera_settings(config, detector):
    width = detector.camera_width()
    height = detector.camera_height()
    if width and height:
        config['camera_width'] = int(width)
        config['camera_height'] = int(height)
    return detector.camera_format()


def make_payload(config, frame, detector):
    detections = detector.detect(frame)
    bbox = config.get('bbox', DEFAULT_PAYLOAD['bbox'])
    if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
        bbox = DEFAULT_PAYLOAD['bbox']
    return {
        'type': 'detection',
        'stamp': now(),
        'frame_id': str(config.get('frame_id', 'maixcampro')),
        'detections': detections,
    }


def connect_client(config):
    host = str(config.get('rk_host', '192.168.2.62'))
    port = int(config.get('rk_port', 9100))
    while True:
        try:
            sock = socket.create_connection((host, port), timeout=5.0)
            log('connected to %s:%s' % (host, port))
            return sock
        except OSError as exc:
            log('connect to %s:%s failed: %s' % (host, port, exc))
            time.sleep(2.0)


def send_payload(sock, payload):
    message = (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')
    sock.sendall(message)


def read_frame(camera_source):
    frame = camera_source.read()
    if isinstance(frame, tuple) and len(frame) == 2:
        ok, image = frame
        if not ok:
            raise RuntimeError('camera read returned false')
        frame = image
    if frame is None:
        raise RuntimeError('camera read returned no frame')
    return frame


def smoke_mode(config):
    detector = open_detector(config)
    camera_format = apply_detector_camera_settings(config, detector)
    camera_source, backend = open_camera(config, camera_format=camera_format)
    width = int(config.get('camera_width', 640))
    height = int(config.get('camera_height', 480))
    frame = read_frame(camera_source)
    width, height = frame_dimensions(frame, width, height)
    log('camera ready backend=%s detector=%s size=%dx%d' %
        (backend, detector.name, width, height))
    sock = connect_client(config)
    try:
        send_payload(sock, make_payload(config, frame, detector))
        log('sent one detection payload')
    finally:
        try:
            sock.close()
        except Exception:
            pass
        close_camera(camera_source)


def loop_mode(config):
    detector = open_detector(config)
    camera_format = apply_detector_camera_settings(config, detector)
    camera_source, backend = open_camera(config, camera_format=camera_format)
    width = int(config.get('camera_width', 640))
    height = int(config.get('camera_height', 480))
    publish_hz = max(0.1, float(config.get('publish_hz', 2.0)))
    publish_interval = 1.0 / publish_hz
    last_report = now()
    last_publish = now() - publish_interval
    sent_count = 0
    last_detection_count = 0
    last_labels = []
    frame_count = 0
    fps_window_start = now()
    sock = None
    try:
        while True:
            frame = read_frame(camera_source)
            frame_count += 1
            width, height = frame_dimensions(frame, width, height)
            current = now()
            if current - fps_window_start >= 1.0:
                fps = frame_count / max(0.001, current - fps_window_start)
                log('camera backend=%s detector=%s size=%dx%d fps=%.2f' %
                    (backend, detector.name, width, height, fps))
                fps_window_start = current
                frame_count = 0
            if current - last_publish >= publish_interval:
                if sock is None:
                    sock = connect_client(config)
                try:
                    payload = make_payload(config, frame, detector)
                    send_payload(sock, payload)
                    sent_count += 1
                    detections = payload.get('detections') or []
                    last_detection_count = len(detections)
                    last_labels = [str(item.get('label', '')) for item in detections[:5]]
                    last_publish = current
                except OSError as exc:
                    log('send failed: %s' % exc)
                    try:
                        sock.close()
                    except Exception:
                        pass
                    sock = None
                    time.sleep(1.0)
            if current - last_report >= 5.0:
                log('publish status sent=%d last_detection_count=%d labels=%s' %
                    (sent_count, last_detection_count, ','.join(last_labels) or 'none'))
                last_report = current
    finally:
        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass
        close_camera(camera_source)


def main():
    args = parse_args()
    config = merge_config(args)
    if str(config.get('transport', 'tcp_client')) != 'tcp_client':
        raise SystemExit('unsupported transport: %s' % config.get('transport'))
    mode = str(config.get('mode', 'smoke'))
    log('config mode=%s host=%s port=%s camera=%s detector=%s model=%s publish_hz=%s' % (
        mode,
        config.get('rk_host'),
        config.get('rk_port'),
        config.get('camera_backend'),
        config.get('detector_backend'),
        config.get('model_path'),
        config.get('publish_hz'),
    ))
    if mode == 'loop':
        loop_mode(config)
    else:
        smoke_mode(config)


if __name__ == '__main__':
    main()
