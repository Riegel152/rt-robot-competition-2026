#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Small ROS1 web viewer for RT robot mapping.

It subscribes to:
  - /scan: sensor_msgs/LaserScan
  - /map: nav_msgs/OccupancyGrid

Run on RK3588 after sourcing ROS:
  source /home/zonesion/Desktop/rt_robot_competition_2026/scripts/setup_env.sh
  python3 /root/robot_map_viewer.py --host 0.0.0.0 --port 8091
"""

from __future__ import annotations

import argparse
import base64
import datetime as _dt
import io
import json
import math
from pathlib import Path
import threading
import time
from typing import Any
import zipfile

from flask import Flask, jsonify, Response, send_from_directory
from PIL import Image

import rospy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>机器狗实时地图</title>
  <style>
    :root {
      --bg: #0d1015;
      --panel: #171b22;
      --text: #f4f7fb;
      --muted: #9aa5b5;
      --border: #2b3340;
      --scan: #26d07c;
      --robot: #ffcc4d;
    }
    body {
      margin: 0;
      font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    main {
      width: min(1100px, calc(100vw - 24px));
      margin: 18px auto;
    }
    header {
      display: flex;
      align-items: end;
      justify-content: space-between;
      gap: 12px;
      margin-bottom: 12px;
    }
    h1 {
      font-size: 24px;
      margin: 0;
    }
    .status {
      display: flex;
      flex-wrap: wrap;
      gap: 8px;
      color: var(--muted);
      font-size: 13px;
    }
    .pill {
      border: 1px solid var(--border);
      border-radius: 999px;
      padding: 7px 10px;
      background: var(--panel);
    }
    .wrap {
      border: 1px solid var(--border);
      border-radius: 8px;
      overflow: hidden;
      background: #05070a;
    }
    canvas {
      width: 100%;
      height: min(78vh, 760px);
      display: block;
    }
    .foot {
      color: var(--muted);
      margin-top: 10px;
      font-size: 13px;
      line-height: 1.6;
    }
  </style>
</head>
<body>
  <main>
    <header>
      <h1>机器狗实时地图</h1>
      <div class="status">
        <span class="pill" id="mapState">map: -</span>
        <span class="pill" id="scanState">scan: -</span>
        <span class="pill" id="rosState">ros: -</span>
      </div>
    </header>
    <div class="wrap">
      <canvas id="view"></canvas>
    </div>
    <div class="foot">
      黑/白/灰为 /map 占据栅格；绿色点为 /scan 实时雷达点。当前如果没有 /map，页面仍会显示雷达扫描。
    </div>
  </main>

  <script>
    const canvas = document.getElementById('view');
    const ctx = canvas.getContext('2d');
    let latestMap = null;
    let latestScan = null;

    function resize() {
      const rect = canvas.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      canvas.width = Math.max(300, Math.floor(rect.width * dpr));
      canvas.height = Math.max(300, Math.floor(rect.height * dpr));
    }

    function setText(id, text) {
      document.getElementById(id).textContent = text;
    }

    async function poll() {
      try {
        const [statusRes, scanRes, mapRes] = await Promise.all([
          fetch('/api/status'),
          fetch('/api/scan'),
          fetch('/api/map')
        ]);
        const status = await statusRes.json();
        latestScan = await scanRes.json();
        const mapPayload = await mapRes.json();
        latestMap = mapPayload.available ? mapPayload : null;
        setText('rosState', 'ros: ' + (status.ros_ok ? 'ok' : 'waiting'));
        setText('scanState', 'scan: ' + (status.scan_age_s === null ? '-' : status.scan_age_s + 's'));
        setText('mapState', 'map: ' + (status.map_age_s === null ? '-' : status.map_age_s + 's'));
      } catch (err) {
        setText('rosState', 'ros: error');
      }
      draw();
    }

    function drawGrid(cx, cy, scale) {
      ctx.strokeStyle = '#151b23';
      ctx.lineWidth = 1;
      const step = scale;
      for (let x = cx % step; x < canvas.width; x += step) {
        ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, canvas.height); ctx.stroke();
      }
      for (let y = cy % step; y < canvas.height; y += step) {
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(canvas.width, y); ctx.stroke();
      }
    }

    function drawRobot(cx, cy) {
      ctx.fillStyle = '#ffcc4d';
      ctx.beginPath();
      ctx.arc(cx, cy, 6, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#ffcc4d';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + 18, cy);
      ctx.stroke();
    }

    function draw() {
      resize();
      ctx.fillStyle = '#05070a';
      ctx.fillRect(0, 0, canvas.width, canvas.height);

      const hasMap = latestMap && latestMap.image;
      let cx = canvas.width / 2;
      let cy = canvas.height / 2;
      let scanScale = Math.min(canvas.width, canvas.height) / 8.0;

      drawGrid(cx, cy, scanScale);

      if (hasMap) {
        const img = new Image();
        img.onload = () => {
          ctx.fillStyle = '#05070a';
          ctx.fillRect(0, 0, canvas.width, canvas.height);
          const margin = 24;
          const scale = Math.min((canvas.width - margin * 2) / img.width,
                                 (canvas.height - margin * 2) / img.height);
          const w = img.width * scale;
          const h = img.height * scale;
          const x = (canvas.width - w) / 2;
          const y = (canvas.height - h) / 2;
          ctx.imageSmoothingEnabled = false;
          ctx.drawImage(img, x, y, w, h);
          drawScan(cx, cy, scanScale);
          drawRobot(cx, cy);
        };
        img.src = latestMap.image;
      } else {
        drawScan(cx, cy, scanScale);
        drawRobot(cx, cy);
      }
    }

    function drawScan(cx, cy, scale) {
      const points = latestScan && latestScan.points ? latestScan.points : [];
      ctx.fillStyle = '#26d07c';
      for (const p of points) {
        const x = cx + p[0] * scale;
        const y = cy - p[1] * scale;
        if (x >= 0 && x < canvas.width && y >= 0 && y < canvas.height) {
          ctx.fillRect(x - 1, y - 1, 3, 3);
        }
      }
    }

    window.addEventListener('resize', draw);
    setInterval(poll, 500);
    poll();
  </script>
</body>
</html>
"""


# Refreshed scan/map viewer UI. ROS subscriptions and API payloads stay unchanged.
HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>实时雷达地图</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #0f1113;
      --surface: #171a1d;
      --surface-2: #202428;
      --line: #343a40;
      --text: #f2f5f4;
      --muted: #a4ada8;
      --green: #36c275;
      --cyan: #58c7c2;
      --amber: #d8a53f;
      --shadow: 0 18px 48px rgba(0, 0, 0, .28);
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      min-height: 100vh;
      font-family: Inter, ui-sans-serif, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      background:
        radial-gradient(circle at 8% 0%, rgba(54, 194, 117, .12), transparent 28%),
        linear-gradient(180deg, #121518 0%, var(--bg) 62%);
      color: var(--text);
    }
    main {
      width: min(1180px, calc(100vw - 24px));
      margin: 16px auto;
      display: grid;
      gap: 12px;
    }
    header {
      display: flex;
      justify-content: space-between;
      align-items: end;
      gap: 14px;
      padding: 4px 2px;
    }
    h1 {
      margin: 0;
      font-size: clamp(22px, 3vw, 32px);
      line-height: 1.08;
      letter-spacing: 0;
    }
    .sub {
      margin-top: 8px;
      color: var(--muted);
      font-size: 13px;
    }
    .status {
      display: flex;
      flex-wrap: wrap;
      justify-content: flex-end;
      gap: 8px;
    }
    .pill {
      min-height: 34px;
      display: inline-flex;
      align-items: center;
      gap: 8px;
      border: 1px solid var(--line);
      border-radius: 999px;
      padding: 7px 11px;
      background: rgba(23, 26, 29, .88);
      color: var(--muted);
      font-size: 13px;
      white-space: nowrap;
    }
    .dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: #737d77;
    }
    .ok .dot { background: var(--green); }
    .map-shell {
      display: grid;
      grid-template-columns: minmax(0, 1fr) 260px;
      gap: 12px;
      min-height: calc(100vh - 112px);
    }
    .viewer, .side {
      border: 1px solid var(--line);
      border-radius: 8px;
      background: rgba(23, 26, 29, .94);
      box-shadow: var(--shadow);
      min-width: 0;
    }
    .viewer {
      overflow: hidden;
      display: grid;
      grid-template-rows: auto 1fr;
    }
    .toolbar {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
      padding: 12px 14px;
      border-bottom: 1px solid var(--line);
      color: var(--muted);
      font-size: 13px;
      background: rgba(32, 36, 40, .62);
    }
    .toolbar-left {
      min-width: 0;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 10px;
    }
    .mode-tabs {
      display: inline-flex;
      gap: 4px;
      padding: 3px;
      border: 1px solid var(--line);
      border-radius: 999px;
      background: #111416;
    }
    .mode-tabs button {
      min-height: 30px;
      border: 0;
      border-radius: 999px;
      padding: 5px 11px;
      color: var(--muted);
      background: transparent;
      cursor: pointer;
      font: inherit;
      white-space: nowrap;
    }
    .mode-tabs button.active {
      color: #07110d;
      background: var(--green);
      font-weight: 700;
    }
    .action-btn {
      min-height: 34px;
      border: 1px solid var(--line);
      border-radius: 999px;
      padding: 7px 11px;
      color: var(--text);
      background: #111416;
      cursor: pointer;
      font: inherit;
      white-space: nowrap;
    }
    .action-btn:hover { border-color: var(--green); }
    canvas {
      width: 100%;
      height: min(78vh, 760px);
      min-height: 520px;
      display: block;
      background: #070909;
    }
    .side {
      padding: 14px;
      display: grid;
      align-content: start;
      gap: 10px;
    }
    h2 {
      margin: 0 0 4px;
      font-size: 15px;
      letter-spacing: 0;
    }
    .metric {
      border: 1px solid var(--line);
      border-radius: 8px;
      padding: 11px;
      background: #111416;
    }
    .metric span {
      display: block;
      color: var(--muted);
      font-size: 12px;
      margin-bottom: 7px;
    }
    .metric strong {
      font-size: 18px;
      color: var(--text);
      overflow-wrap: anywhere;
    }
    .legend {
      display: grid;
      gap: 8px;
      color: var(--muted);
      font-size: 13px;
    }
    .legend-row { display: flex; align-items: center; gap: 8px; }
    .swatch { width: 16px; height: 10px; border-radius: 3px; }
    .scan { background: var(--green); }
    .robot { background: var(--amber); }
    .map-free { background: #e8ecea; }
    .map-wall { background: #1a1d20; border: 1px solid #5a6268; }
    @media (max-width: 900px) {
      header { align-items: stretch; flex-direction: column; }
      .status { justify-content: flex-start; }
      .map-shell { grid-template-columns: 1fr; }
      canvas { min-height: 440px; height: 62vh; }
    }
  </style>
</head>
<body>
  <main>
    <header>
      <div>
        <h1>实时雷达地图</h1>
        <div class="sub">显示 /scan 点云；如果 SLAM 输出 /map，会自动叠加占据栅格地图。</div>
      </div>
      <div class="status">
        <span class="pill" id="rosPill"><span class="dot"></span><span id="rosState">ros -</span></span>
        <span class="pill" id="scanPill"><span class="dot"></span><span id="scanState">scan -</span></span>
        <span class="pill" id="mapPill"><span class="dot"></span><span id="mapState">map -</span></span>
      </div>
    </header>

    <div class="map-shell">
      <section class="viewer">
        <div class="toolbar">
          <div class="toolbar-left">
            <span id="frameText">frame -</span>
            <span id="modeHint">点云模式：只显示 /scan 绿色点云</span>
          </div>
          <div class="mode-tabs" role="tablist" aria-label="显示模式">
            <button id="cloudModeBtn" type="button" class="active" onclick="setMode('cloud')">点云模式</button>
            <button id="mapModeBtn" type="button" onclick="setMode('map')">建图模式</button>
          </div>
          <button class="action-btn" type="button" onclick="saveMap()">保存地图</button>
        </div>
        <canvas id="view"></canvas>
      </section>

      <aside class="side">
        <h2>数据状态</h2>
        <div class="metric"><span>Scan Points</span><strong id="scanPoints">-</strong></div>
        <div class="metric"><span>Scan Age</span><strong id="scanAge">-</strong></div>
        <div class="metric"><span>Map Age</span><strong id="mapAge">-</strong></div>
        <div class="metric"><span>Map</span><strong id="mapAvailable">-</strong></div>
        <div class="metric"><span>Save</span><strong id="saveStatus">-</strong></div>
        <h2>图例</h2>
        <div class="legend">
          <div class="legend-row"><span class="swatch scan"></span><span>/scan 雷达点</span></div>
          <div class="legend-row"><span class="swatch robot"></span><span>base_link 原点</span></div>
          <div class="legend-row"><span class="swatch map-free"></span><span>空闲区域</span></div>
          <div class="legend-row"><span class="swatch map-wall"></span><span>障碍/墙体</span></div>
        </div>
      </aside>
    </div>
  </main>

  <script>
    const canvas = document.getElementById('view');
    const ctx = canvas.getContext('2d');
    let latestMap = null;
    let latestScan = null;
    let latestStatus = null;
    let viewMode = localStorage.getItem('robot-map-view-mode') || 'cloud';

    function resize() {
      const rect = canvas.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      canvas.width = Math.max(300, Math.floor(rect.width * dpr));
      canvas.height = Math.max(300, Math.floor(rect.height * dpr));
    }
    function setText(id, text) {
      document.getElementById(id).textContent = text;
    }
    function setPill(id, ok) {
      document.getElementById(id).className = 'pill ' + (ok ? 'ok' : '');
    }
    function setMode(mode) {
      viewMode = mode === 'map' ? 'map' : 'cloud';
      localStorage.setItem('robot-map-view-mode', viewMode);
      document.getElementById('cloudModeBtn').classList.toggle('active', viewMode === 'cloud');
      document.getElementById('mapModeBtn').classList.toggle('active', viewMode === 'map');
      setText(
        'modeHint',
        viewMode === 'cloud'
          ? '点云模式：只显示 /scan 绿色点云'
          : '建图模式：只显示 SLAM 实时 /map'
      );
      draw();
    }
    async function saveMap() {
      setText('saveStatus', 'saving...');
      try {
        const res = await fetch('/api/save_map', { method: 'POST' });
        const payload = await res.json();
        if (!payload.ok) {
          setText('saveStatus', payload.error || 'failed');
          return;
        }
        setText('saveStatus', payload.name + ' saved');
        const a = document.createElement('a');
        a.href = payload.download_zip_url || payload.download_png_url;
        a.download = payload.zip || (payload.name + '.png');
        a.style.display = 'none';
        document.body.appendChild(a);
        a.click();
        a.remove();
        const saveEl = document.getElementById('saveStatus');
        saveEl.textContent = '';
        const link = document.createElement('a');
        link.href = payload.download_zip_url;
        link.download = payload.zip;
        link.textContent = payload.name + ' zip';
        link.style.color = '#36c275';
        saveEl.appendChild(link);
      } catch (err) {
        setText('saveStatus', String(err));
      }
    }
    async function poll() {
      try {
        const [statusRes, scanRes, mapRes] = await Promise.all([
          fetch('/api/status'),
          fetch('/api/scan'),
          fetch('/api/map')
        ]);
        latestStatus = await statusRes.json();
        latestScan = await scanRes.json();
        const mapPayload = await mapRes.json();
        latestMap = mapPayload.available ? mapPayload : null;
        updateStatus(latestStatus);
      } catch (err) {
        setText('rosState', 'ros error');
        setPill('rosPill', false);
      }
      draw();
    }
    function updateStatus(s) {
      const scanOk = s.scan_age_s !== null && s.scan_age_s < 2.0;
      const mapOk = s.map_age_s !== null && s.map_age_s < 5.0;
      setText('rosState', 'ros ' + (s.ros_ok ? 'ok' : 'waiting'));
      setText('scanState', 'scan ' + (scanOk ? 'ok' : '-'));
      setText('mapState', 'map ' + (s.map_available ? 'ok' : '-'));
      setPill('rosPill', s.ros_ok);
      setPill('scanPill', scanOk);
      setPill('mapPill', mapOk);
      setText('scanPoints', String(s.scan_points ?? 0));
      setText('scanAge', s.scan_age_s === null ? '-' : s.scan_age_s + 's');
      setText('mapAge', s.map_age_s === null ? '-' : s.map_age_s + 's');
      setText('mapAvailable', s.map_available ? 'available' : 'not yet');
      setText('frameText', 'frame ' + (s.scan_frame || '-'));
    }
    function drawGrid(cx, cy, scale) {
      ctx.strokeStyle = '#151b23';
      ctx.lineWidth = 1;
      const step = scale;
      for (let x = cx % step; x < canvas.width; x += step) {
        ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, canvas.height); ctx.stroke();
      }
      for (let y = cy % step; y < canvas.height; y += step) {
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(canvas.width, y); ctx.stroke();
      }
    }
    function drawRobot(cx, cy) {
      ctx.fillStyle = '#d8a53f';
      ctx.beginPath();
      ctx.arc(cx, cy, 7, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#d8a53f';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + 22, cy);
      ctx.stroke();
    }
    function drawMessage(text, subtext) {
      ctx.fillStyle = '#a4ada8';
      ctx.textAlign = 'center';
      ctx.font = '600 20px system-ui, sans-serif';
      ctx.fillText(text, canvas.width / 2, canvas.height / 2 - 10);
      if (subtext) {
        ctx.font = '13px system-ui, sans-serif';
        ctx.fillText(subtext, canvas.width / 2, canvas.height / 2 + 18);
      }
      ctx.textAlign = 'start';
    }
    function drawScan(cx, cy, scale) {
      const points = latestScan && latestScan.points ? latestScan.points : [];
      ctx.fillStyle = '#36c275';
      for (const p of points) {
        const x = cx + p[0] * scale;
        const y = cy - p[1] * scale;
        if (x >= 0 && x < canvas.width && y >= 0 && y < canvas.height) {
          ctx.fillRect(x - 1, y - 1, 3, 3);
        }
      }
    }
    function draw() {
      resize();
      ctx.fillStyle = '#070909';
      ctx.fillRect(0, 0, canvas.width, canvas.height);
      const cx = canvas.width / 2;
      const cy = canvas.height / 2;
      const scanScale = Math.min(canvas.width, canvas.height) / 8.0;
      drawGrid(cx, cy, scanScale);
      if (viewMode === 'cloud') {
        drawScan(cx, cy, scanScale);
        if (!latestScan || !latestScan.points || latestScan.points.length === 0) {
          drawMessage('等待雷达点云', '确认 /scan 正在发布');
        }
        return;
      }

      if (latestMap && latestMap.image) {
        const img = new Image();
        img.onload = () => {
          ctx.fillStyle = '#070909';
          ctx.fillRect(0, 0, canvas.width, canvas.height);
          const margin = 24;
          const scale = Math.min((canvas.width - margin * 2) / img.width,
                                 (canvas.height - margin * 2) / img.height);
          const w = img.width * scale;
          const h = img.height * scale;
          const x = (canvas.width - w) / 2;
          const y = (canvas.height - h) / 2;
          ctx.imageSmoothingEnabled = false;
          ctx.drawImage(img, x, y, w, h);
        };
        img.src = latestMap.image;
      } else {
        drawMessage('等待建图数据', '确认 gmapping 已启动并发布 /map');
      }
    }
    window.addEventListener('resize', draw);
    setMode(viewMode);
    setInterval(poll, 500);
    poll();
  </script>
</body>
</html>
"""


class RosMapStore:
    def __init__(self, scan_topic: str, map_topic: str, max_scan_points: int) -> None:
        self.lock = threading.Lock()
        self.scan_topic = scan_topic
        self.map_topic = map_topic
        self.max_scan_points = max_scan_points
        self.scan_points: list[list[float]] = []
        self.scan_stamp = 0.0
        self.scan_frame = ""
        self.map_msg: OccupancyGrid | None = None
        self.map_stamp = 0.0
        self.map_png_cache = ""
        self.map_cache_stamp = 0.0

        rospy.Subscriber(scan_topic, LaserScan, self.on_scan, queue_size=2)
        rospy.Subscriber(map_topic, OccupancyGrid, self.on_map, queue_size=1)

    def on_scan(self, msg: LaserScan) -> None:
        points: list[list[float]] = []
        step = max(1, int(math.ceil(len(msg.ranges) / float(self.max_scan_points))))
        angle = msg.angle_min
        for idx, value in enumerate(msg.ranges):
            if idx % step != 0:
                angle += msg.angle_increment
                continue
            if math.isfinite(value) and msg.range_min <= value <= msg.range_max:
                points.append([value * math.cos(angle), value * math.sin(angle)])
            angle += msg.angle_increment
        with self.lock:
            self.scan_points = points
            self.scan_stamp = time.time()
            self.scan_frame = msg.header.frame_id

    def on_map(self, msg: OccupancyGrid) -> None:
        with self.lock:
            self.map_msg = msg
            self.map_stamp = time.time()
            self.map_png_cache = ""
            self.map_cache_stamp = 0.0

    def status(self) -> dict[str, Any]:
        now = time.time()
        with self.lock:
            scan_age = None if self.scan_stamp <= 0.0 else round(now - self.scan_stamp, 2)
            map_age = None if self.map_stamp <= 0.0 else round(now - self.map_stamp, 2)
            return {
                "ros_ok": not rospy.is_shutdown(),
                "scan_topic": self.scan_topic,
                "map_topic": self.map_topic,
                "scan_age_s": scan_age,
                "map_age_s": map_age,
                "scan_points": len(self.scan_points),
                "scan_frame": self.scan_frame,
                "map_available": self.map_msg is not None,
            }

    def scan_payload(self) -> dict[str, Any]:
        with self.lock:
            return {
                "available": self.scan_stamp > 0.0,
                "frame": self.scan_frame,
                "stamp": self.scan_stamp,
                "points": self.scan_points,
            }

    def map_payload(self) -> dict[str, Any]:
        with self.lock:
            msg = self.map_msg
            if msg is None:
                return {"available": False}
            if self.map_png_cache:
                return {
                    "available": True,
                    "stamp": self.map_stamp,
                    "width": msg.info.width,
                    "height": msg.info.height,
                    "resolution": msg.info.resolution,
                    "image": self.map_png_cache,
                }
            image = self._map_to_png_data_url(msg)
            self.map_png_cache = image
            self.map_cache_stamp = self.map_stamp
            return {
                "available": True,
                "stamp": self.map_stamp,
                "width": msg.info.width,
                "height": msg.info.height,
                "resolution": msg.info.resolution,
                "image": image,
            }

    @staticmethod
    def _map_to_image(msg: OccupancyGrid) -> Image.Image:
        width = int(msg.info.width)
        height = int(msg.info.height)
        img = Image.new("RGB", (width, height), (128, 128, 128))
        pixels = img.load()
        data = msg.data
        for y in range(height):
            src_y = height - 1 - y
            row = src_y * width
            for x in range(width):
                value = data[row + x]
                if value < 0:
                    color = (128, 128, 128)
                elif value >= 65:
                    color = (20, 20, 20)
                else:
                    color = (245, 245, 245)
                pixels[x, y] = color
        return img

    def save_map(self, output_dir: str) -> dict[str, Any]:
        with self.lock:
            msg = self.map_msg
            stamp = self.map_stamp
        if msg is None:
            raise RuntimeError("no /map available yet")

        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)
        name = _dt.datetime.now().strftime("robot_map_%Y%m%d_%H%M%S")
        png_path = out / (name + ".png")
        json_path = out / (name + ".json")
        zip_path = out / (name + ".zip")

        img = self._map_to_image(msg)
        img.save(png_path)
        meta = {
            "name": name,
            "saved_at": time.time(),
            "map_stamp": stamp,
            "width": msg.info.width,
            "height": msg.info.height,
            "resolution": msg.info.resolution,
            "origin": {
                "x": msg.info.origin.position.x,
                "y": msg.info.origin.position.y,
                "z": msg.info.origin.position.z,
            },
            "png": str(png_path),
        }
        json_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            zf.write(png_path, arcname=png_path.name)
            zf.write(json_path, arcname=json_path.name)
        return {
            "name": name,
            "png": png_path.name,
            "json": json_path.name,
            "zip": zip_path.name,
            "png_path": str(png_path),
            "json_path": str(json_path),
            "zip_path": str(zip_path),
        }

    @staticmethod
    def _map_to_png_data_url(msg: OccupancyGrid) -> str:
        img = RosMapStore._map_to_image(msg)
        buf = io.BytesIO()
        img.save(buf, format="PNG")
        encoded = base64.b64encode(buf.getvalue()).decode("ascii")
        return "data:image/png;base64," + encoded


def create_app(store: RosMapStore) -> Flask:
    app = Flask(__name__)

    @app.route("/", methods=["GET"])
    def index() -> Response:
        return Response(HTML, mimetype="text/html")

    @app.route("/api/status", methods=["GET"])
    def status() -> Any:
        return jsonify(store.status())

    @app.route("/api/scan", methods=["GET"])
    def scan() -> Any:
        return jsonify(store.scan_payload())

    @app.route("/api/map", methods=["GET"])
    def map_data() -> Any:
        return jsonify(store.map_payload())

    @app.route("/api/save_map", methods=["POST"])
    def save_map() -> Any:
        try:
            payload = store.save_map("/root/robot_maps")
            payload["ok"] = True
            payload["download_png_url"] = "/api/download_map/" + payload["png"]
            payload["download_json_url"] = "/api/download_map/" + payload["json"]
            payload["download_zip_url"] = "/api/download_map/" + payload["zip"]
            return jsonify(payload)
        except Exception as exc:  # noqa: BLE001 - shown in UI.
            return jsonify({"ok": False, "error": str(exc)}), 400

    @app.route("/api/download_map/<path:filename>", methods=["GET"])
    def download_map(filename: str) -> Any:
        allowed = filename.startswith("robot_map_") and filename.endswith((".png", ".json", ".zip"))
        if not allowed:
            return jsonify({"ok": False, "error": "invalid map filename"}), 400
        return send_from_directory("/root/robot_maps", filename, as_attachment=True)

    return app


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--map-topic", default="/map")
    parser.add_argument("--max-scan-points", type=int, default=900)
    args = parser.parse_args()

    rospy.init_node("rt_robot_map_web_viewer", anonymous=True, disable_signals=True)
    store = RosMapStore(args.scan_topic, args.map_topic, args.max_scan_points)
    app = create_app(store)
    print(f"Map viewer: http://{args.host}:{args.port}")
    print(f"Subscribing scan={args.scan_topic} map={args.map_topic}")
    app.run(host=args.host, port=args.port, threaded=True)


if __name__ == "__main__":
    main()
