#!/usr/bin/env python3
import argparse
import json
import socket
import time


def build_payload(args):
    bbox = [args.bbox_x, args.bbox_y, args.bbox_w, args.bbox_h]
    return {
        'type': 'detection',
        'stamp': time.time(),
        'frame_id': args.frame_id,
        'detections': [
            {
                'label': args.label,
                'score': args.score,
                'bbox': bbox,
            }
        ],
    }


def send_once(host, port, payload, timeout):
    message = (json.dumps(payload, separators=(',', ':')) + '\n').encode('utf-8')
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.sendall(message)


def parse_args():
    parser = argparse.ArgumentParser(description='Send one MaixCamPro detection line to the RK bridge.')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=9100)
    parser.add_argument('--timeout', type=float, default=5.0)
    parser.add_argument('--frame-id', default='maixcampro')
    parser.add_argument('--label', default='target')
    parser.add_argument('--score', type=float, default=0.92)
    parser.add_argument('--bbox-x', type=int, default=120)
    parser.add_argument('--bbox-y', type=int, default=80)
    parser.add_argument('--bbox-w', type=int, default=64)
    parser.add_argument('--bbox-h', type=int, default=48)
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--interval', type=float, default=0.2)
    return parser.parse_args()


def main():
    args = parse_args()
    payload = build_payload(args)
    for index in range(max(1, args.repeat)):
        send_once(args.host, args.port, payload, args.timeout)
        print('sent detection %d/%d to %s:%s' % (index + 1, max(1, args.repeat), args.host, args.port))
        if index + 1 < max(1, args.repeat):
            time.sleep(max(0.0, args.interval))


if __name__ == '__main__':
    main()
