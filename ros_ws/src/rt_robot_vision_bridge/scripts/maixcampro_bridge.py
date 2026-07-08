#!/usr/bin/env python3
import json
import socket
import time

import rospy
from rt_robot_msgs.msg import VisionDetection, VisionDetections
from std_msgs.msg import String


def _param(name, default):
    private_name = '~' + name
    if rospy.has_param(private_name):
        return rospy.get_param(private_name)
    return rospy.get_param('/vision/' + name, default)


def _stamp_from_payload(payload):
    stamp = payload.get('stamp')
    if stamp is None:
        return rospy.Time.now()
    try:
        return rospy.Time.from_sec(float(stamp))
    except (TypeError, ValueError):
        rospy.logwarn('invalid MaixCamPro stamp %r, using ROS time', stamp)
        return rospy.Time.now()


def to_msg(payload):
    out = VisionDetections()
    out.header.stamp = _stamp_from_payload(payload)
    out.header.frame_id = str(payload.get('frame_id', 'maixcampro'))
    for item in payload.get('detections', []):
        if not isinstance(item, dict):
            continue
        det = VisionDetection()
        det.label = str(item.get('label', 'unknown'))
        try:
            det.score = float(item.get('score', 0.0))
        except (TypeError, ValueError):
            det.score = 0.0
        bbox = item.get('bbox', [0, 0, 0, 0])
        if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
            bbox = [0, 0, 0, 0]
        try:
            det.x = int(bbox[0])
            det.y = int(bbox[1])
            det.width = int(bbox[2])
            det.height = int(bbox[3])
        except (TypeError, ValueError, IndexError):
            det.x = 0
            det.y = 0
            det.width = 0
            det.height = 0
        out.detections.append(det)
    return out


def _addr_to_string(addr):
    if not addr:
        return ''
    try:
        return '%s:%s' % (addr[0], addr[1])
    except (IndexError, TypeError):
        return str(addr)


def publish_status(status_pub, status):
    status['stamp'] = rospy.Time.now().to_sec()
    status_pub.publish(String(data=json.dumps(status, separators=(',', ':'), sort_keys=True)))


def serve_connection(conn, addr, pub, status_pub, status):
    buf = b''
    conn.settimeout(1.0)
    status['state'] = 'connected'
    status['connected'] = True
    status['last_client'] = _addr_to_string(addr)
    status['last_error'] = ''
    publish_status(status_pub, status)
    while not rospy.is_shutdown():
        try:
            chunk = conn.recv(4096)
        except socket.timeout:
            continue
        if not chunk:
            break
        buf += chunk
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            if not line.strip():
                continue
            try:
                payload = json.loads(line.decode('utf-8'))
                msg_type = payload.get('type', 'detection')
                if msg_type != 'detection':
                    rospy.logdebug('ignoring MaixCamPro message type %r', msg_type)
                    continue
                msg = to_msg(payload)
                pub.publish(msg)
                status['message_count'] += 1
                status['detection_count'] += len(msg.detections)
                status['last_message_stamp'] = msg.header.stamp.to_sec()
                status['last_error'] = ''
                publish_status(status_pub, status)
            except Exception as exc:
                status['last_error'] = str(exc)
                publish_status(status_pub, status)
                rospy.logwarn('invalid MaixCamPro line: %s', exc)


def main():
    rospy.init_node('maixcampro_bridge')
    host = _param('host', '0.0.0.0')
    port = int(_param('port', 9100))
    output_topic = _param('output_topic', '/vision/detections')
    status_topic = _param('status_topic', '/vision/bridge_status')
    status_interval = float(_param('status_interval', 1.0))
    pub = rospy.Publisher(output_topic, VisionDetections, queue_size=10)
    status_pub = rospy.Publisher(status_topic, String, queue_size=10, latch=True)
    status = {
        'state': 'starting',
        'connected': False,
        'host': host,
        'port': port,
        'output_topic': output_topic,
        'status_topic': status_topic,
        'last_client': '',
        'message_count': 0,
        'detection_count': 0,
        'last_message_stamp': 0.0,
        'last_error': '',
    }

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((host, port))
    server.listen(1)
    server.settimeout(1.0)
    status['state'] = 'listening'
    publish_status(status_pub, status)
    rospy.loginfo(
        'MaixCamPro bridge listening on %s:%s and publishing %s, status %s',
        host, port, output_topic, status_topic)

    try:
        last_status = 0.0
        while not rospy.is_shutdown():
            now = time.time()
            if now - last_status >= status_interval:
                publish_status(status_pub, status)
                last_status = now
            try:
                conn, addr = server.accept()
            except socket.timeout:
                continue
            rospy.loginfo('MaixCamPro connected from %s', addr)
            with conn:
                serve_connection(conn, addr, pub, status_pub, status)
            status['state'] = 'listening'
            status['connected'] = False
            publish_status(status_pub, status)
            rospy.loginfo('MaixCamPro disconnected')
    finally:
        status['state'] = 'closed'
        status['connected'] = False
        publish_status(status_pub, status)
        server.close()


if __name__ == '__main__':
    main()
