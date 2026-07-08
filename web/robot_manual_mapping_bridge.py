#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Manual mapping odometry bridge.

This node is a temporary mapping aid for the current quadruped:
  - reads the web controller status from http://127.0.0.1:8090/api/status
  - reads IMU yaw from http://127.0.0.1:8092/api/imu
  - estimates distance by gait-cycle counting
  - publishes a coarse /odom and odom -> base_link TF for gmapping

It does not send any robot motion command. It only observes the web-control
state and IMU heading. Tune --meters-per-cycle after measuring real displacement.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import time
from pathlib import Path
from typing import Any
from urllib.request import urlopen

import rospy
import tf
from nav_msgs.msg import Odometry


WALK_EVENT_RE = re.compile(r"walk\s+vx=([-+]?\d+(?:\.\d+)?)")


def fetch_json(url: str, timeout: float = 0.25) -> dict[str, Any]:
    with urlopen(url, timeout=timeout) as response:
        return json.loads(response.read().decode("utf-8"))


def angle_wrap(value: float) -> float:
    return math.atan2(math.sin(value), math.cos(value))


def parse_walk_vx(status: dict[str, Any]) -> float:
    if not status.get("running"):
        return 0.0
    event = str(status.get("last_event") or "")
    match = WALK_EVENT_RE.search(event)
    if not match:
        return 0.0
    try:
        return float(match.group(1))
    except ValueError:
        return 0.0


class ManualMappingBridge:
    def __init__(self, args: argparse.Namespace) -> None:
        self.control_url = args.control_url.rstrip("/")
        self.imu_url = args.imu_url.rstrip("/")
        self.meters_per_cycle = float(args.meters_per_cycle)
        self.cycle_period = float(args.cycle_period)
        self.reference_vx = float(args.reference_vx)
        self.deadband_vx = float(args.deadband_vx)
        self.max_speed = float(args.max_speed)
        self.base_frame = args.base_frame
        self.odom_frame = args.odom_frame
        self.status_file = args.status_file

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.yaw_zero: float | None = None
        self.cycle_count = 0.0
        self.last_vx = 0.0
        self.last_status_write = 0.0
        self.last_t = time.time()
        self.last_status_error = ""

        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=20)
        self.tf_broadcaster = tf.TransformBroadcaster()

    def read_inputs(self) -> tuple[float, float, bool]:
        vx_cmd = 0.0
        try:
            status = fetch_json(self.control_url + "/api/status")
            vx_cmd = parse_walk_vx(status)
        except Exception as exc:  # noqa: BLE001 - report but keep publishing odom.
            self.last_status_error = "control: %s" % exc

        try:
            imu = fetch_json(self.imu_url + "/api/imu")
            if imu.get("ok") and imu.get("yaw_deg") is not None:
                yaw_abs = math.radians(float(imu["yaw_deg"]))
                if self.yaw_zero is None:
                    self.yaw_zero = yaw_abs
                self.yaw = angle_wrap(yaw_abs - self.yaw_zero)
        except Exception as exc:  # noqa: BLE001
            self.last_status_error = "imu: %s" % exc

        if abs(vx_cmd) < self.deadband_vx:
            return 0.0, self.yaw, False

        direction = 1.0 if vx_cmd > 0.0 else -1.0
        speed_scale = min(2.0, max(0.25, abs(vx_cmd) / max(0.001, self.reference_vx)))
        cycle_speed = self.meters_per_cycle / max(0.001, self.cycle_period)
        vx = direction * cycle_speed * speed_scale
        vx = max(-self.max_speed, min(self.max_speed, vx))
        return vx, self.yaw, True

    def step(self) -> None:
        now = time.time()
        dt = max(0.0, min(0.2, now - self.last_t))
        self.last_t = now

        vx, yaw, walking = self.read_inputs()
        self.last_vx = vx
        if walking:
            self.cycle_count += dt / max(0.001, self.cycle_period)
        self.x += vx * dt * math.cos(yaw)
        self.y += vx * dt * math.sin(yaw)
        self.publish(now, vx, yaw)
        self.write_status(now)

    def publish(self, stamp_s: float, vx: float, yaw: float) -> None:
        stamp = rospy.Time.from_sec(stamp_s)
        quat = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)

        self.tf_broadcaster.sendTransform(
            (self.x, self.y, 0.0),
            quat,
            stamp,
            self.base_frame,
            self.odom_frame,
        )

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = quat[0]
        msg.pose.pose.orientation.y = quat[1]
        msg.pose.pose.orientation.z = quat[2]
        msg.pose.pose.orientation.w = quat[3]
        msg.twist.twist.linear.x = vx
        msg.twist.twist.angular.z = 0.0
        msg.pose.covariance[0] = 0.12
        msg.pose.covariance[7] = 0.12
        msg.pose.covariance[35] = 0.10
        msg.twist.covariance[0] = 0.18
        msg.twist.covariance[35] = 0.20
        self.odom_pub.publish(msg)

    def write_status(self, now: float) -> None:
        if not self.status_file or now - self.last_status_write < 0.2:
            return
        self.last_status_write = now
        payload = {
            "ok": True,
            "updated_at": now,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw_deg": round(math.degrees(self.yaw), 2),
            "vx": round(self.last_vx, 4),
            "cycle_count": round(self.cycle_count, 3),
            "meters_per_cycle": self.meters_per_cycle,
            "cycle_period": self.cycle_period,
            "last_error": self.last_status_error,
        }
        try:
            path = Path(self.status_file)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        except Exception as exc:  # noqa: BLE001
            self.last_status_error = "status_file: %s" % exc


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--control-url", default="http://127.0.0.1:8090")
    parser.add_argument("--imu-url", default="http://127.0.0.1:8092")
    parser.add_argument("--meters-per-cycle", type=float, default=0.06)
    parser.add_argument("--cycle-period", type=float, default=5.20)
    parser.add_argument("--reference-vx", type=float, default=0.10)
    parser.add_argument("--deadband-vx", type=float, default=0.005)
    parser.add_argument("--max-speed", type=float, default=0.04)
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--status-file", default="/tmp/robot_manual_mapping_bridge_status.json")
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("robot_manual_mapping_bridge", anonymous=False)
    bridge = ManualMappingBridge(args)
    rate = rospy.Rate(args.rate)
    rospy.loginfo(
        "manual mapping bridge started: %.3f m/cycle period=%.2fs ref_vx=%.2f max_speed=%.3f",
        args.meters_per_cycle,
        args.cycle_period,
        args.reference_vx,
        args.max_speed,
    )
    while not rospy.is_shutdown():
        bridge.step()
        rate.sleep()


if __name__ == "__main__":
    main()
