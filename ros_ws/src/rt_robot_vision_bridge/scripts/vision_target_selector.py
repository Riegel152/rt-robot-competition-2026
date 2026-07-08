#!/usr/bin/env python3
import math

import rospy
from rt_robot_msgs.msg import VisionDetection, VisionDetections


def _param(name, default):
    private_name = '~' + name
    if rospy.has_param(private_name):
        return rospy.get_param(private_name)
    return rospy.get_param('/vision/target_selector/' + name, default)


def _parse_labels(value):
    if value is None:
        return set()
    if isinstance(value, str):
        parts = value.split(',')
    elif isinstance(value, (list, tuple)):
        parts = value
    else:
        rospy.logwarn('unsupported target_labels value %r, accepting all labels', value)
        return set()
    return {str(item).strip().lower() for item in parts if str(item).strip()}


def _copy_detection(src):
    out = VisionDetection()
    out.label = src.label
    out.score = src.score
    out.x = src.x
    out.y = src.y
    out.width = src.width
    out.height = src.height
    return out


class VisionTargetSelector:
    def __init__(self):
        self.target_labels = _parse_labels(_param('target_labels', ''))
        self.min_score = float(_param('min_score', 0.4))
        self.selection_mode = str(_param('selection_mode', 'center_priority'))
        self.image_width = float(_param('image_width', 320.0))
        self.image_height = float(_param('image_height', 240.0))
        self.publish_empty = bool(_param('publish_empty', True))
        detections_topic = _param('detections_topic', rospy.get_param('/vision/output_topic', '/vision/detections'))
        target_topic = _param('target_topic', rospy.get_param('/vision/target_topic', '/vision/target'))

        self.pub = rospy.Publisher(target_topic, VisionDetections, queue_size=10)
        self.sub = rospy.Subscriber(detections_topic, VisionDetections, self._on_detections, queue_size=10)

        labels_text = ','.join(sorted(self.target_labels)) if self.target_labels else 'any'
        rospy.loginfo(
            'vision target selector: labels=%s min_score=%.2f mode=%s output=%s',
            labels_text,
            self.min_score,
            self.selection_mode,
            target_topic,
        )

    def _is_candidate(self, det):
        if det.score < self.min_score:
            return False
        if not self.target_labels:
            return True
        return det.label.strip().lower() in self.target_labels

    def _score(self, det):
        area = max(0, det.width) * max(0, det.height)
        if self.selection_mode == 'largest_area':
            return (area, det.score)
        if self.selection_mode == 'highest_score':
            return (det.score, area)

        cx = det.x + det.width * 0.5
        cy = det.y + det.height * 0.5
        dx = (cx - self.image_width * 0.5) / max(self.image_width, 1.0)
        dy = (cy - self.image_height * 0.5) / max(self.image_height, 1.0)
        center_penalty = math.sqrt(dx * dx + dy * dy)
        return (det.score - center_penalty, area)

    def _on_detections(self, msg):
        out = VisionDetections()
        out.header = msg.header

        candidates = [det for det in msg.detections if self._is_candidate(det)]
        if candidates:
            selected = max(candidates, key=self._score)
            out.detections.append(_copy_detection(selected))

        if out.detections or self.publish_empty:
            self.pub.publish(out)


def main():
    rospy.init_node('vision_target_selector')
    VisionTargetSelector()
    rospy.spin()


if __name__ == '__main__':
    main()
