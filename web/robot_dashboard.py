#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Combined dashboard for the quadruped.

The page embeds the existing robot control and lidar map services, and adds a
local IMU attitude panel. The IMU reader is read-only: it never sends servo or
STM32 motion commands.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse
from urllib.request import urlopen

try:
    import serial
except Exception:  # pragma: no cover - shown in web status.
    serial = None  # type: ignore[assignment]


FUNC_REPORT_IMU_RAW = 0x04
FUNC_REPORT_IMU_QUAT = 0x16
FUNC_REPORT_IMU_EULER = 0x26
FUNC_REPORT_BARO = 0x32


class ImuReader:
    def __init__(self, port: str, baud: int) -> None:
        self.port = port
        self.baud = baud
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread: threading.Thread | None = None
        self.state: dict[str, Any] = {
            "ok": False,
            "port": port,
            "baud": baud,
            "age_s": None,
            "updated_at": 0.0,
            "frames": 0,
            "euler_frames": 0,
            "raw_frames": 0,
            "quat_frames": 0,
            "baro_frames": 0,
            "bad_checksum": 0,
            "last_func": "",
            "error": "not started",
            "roll_deg": None,
            "pitch_deg": None,
            "yaw_deg": None,
            "roll_rad": None,
            "pitch_rad": None,
            "yaw_rad": None,
            "accel_g": {"x": None, "y": None, "z": None},
            "gyro_rad_s": {"x": None, "y": None, "z": None},
            "mag_uT": {"x": None, "y": None, "z": None},
            "quat": {"w": None, "x": None, "y": None, "z": None},
            "baro": {"height": None, "temperature": None, "pressure": None},
        }

    def start(self) -> None:
        if self.thread and self.thread.is_alive():
            return
        self.thread = threading.Thread(target=self._run, name="imu-reader", daemon=True)
        self.thread.start()

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            data = dict(self.state)
            data["accel_g"] = dict(self.state["accel_g"])
            data["gyro_rad_s"] = dict(self.state["gyro_rad_s"])
            data["mag_uT"] = dict(self.state["mag_uT"])
            data["quat"] = dict(self.state["quat"])
            data["baro"] = dict(self.state["baro"])
            updated_at = float(data.get("updated_at") or 0.0)
        if updated_at > 0.0:
            data["age_s"] = round(time.time() - updated_at, 2)
            data["ok"] = data["age_s"] <= 1.5
        else:
            data["age_s"] = None
            data["ok"] = False
        return data

    def _update(self, **kwargs: Any) -> None:
        with self.lock:
            self.state.update(kwargs)

    def _run(self) -> None:
        if serial is None:
            self._update(ok=False, error="pyserial is not installed")
            return

        while not self.stop_event.is_set():
            try:
                with serial.Serial(self.port, self.baud, timeout=0.05) as ser:
                    self._update(error="", port=self.port, baud=self.baud)
                    self._read_loop(ser)
            except Exception as exc:  # noqa: BLE001 - hardware errors are surfaced.
                self._update(ok=False, error=str(exc))
                time.sleep(1.0)

    def _read_loop(self, ser: Any) -> None:
        buf = bytearray()
        while not self.stop_event.is_set():
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
                self._parse_buffer(buf)
            else:
                time.sleep(0.01)

    def _parse_buffer(self, buf: bytearray) -> None:
        while True:
            head = buf.find(b"\x7e\x23")
            if head < 0:
                if len(buf) > 128:
                    del buf[:-1]
                return
            if head:
                del buf[:head]
            if len(buf) < 5:
                return

            frame_len = buf[2]
            if frame_len < 5 or frame_len > 40:
                del buf[0]
                continue
            if len(buf) < frame_len:
                return

            frame = bytes(buf[:frame_len])
            del buf[:frame_len]
            if (sum(frame[:-1]) & 0xFF) != frame[-1]:
                with self.lock:
                    self.state["bad_checksum"] += 1
                continue

            func = frame[3]
            payload = frame[4:-1]
            self._handle_frame(func, payload)

    def _handle_frame(self, func: int, payload: bytes) -> None:
        now = time.time()
        updates: dict[str, Any] = {
            "updated_at": now,
            "ok": True,
            "error": "",
            "last_func": f"0x{func:02X}",
        }

        try:
            if func == FUNC_REPORT_IMU_EULER and len(payload) >= 12:
                roll, pitch, yaw = struct.unpack("<fff", payload[:12])
                roll_deg = math.degrees(roll)
                pitch_deg = math.degrees(pitch)
                yaw_deg = math.degrees(yaw)
                updates.update(
                    {
                        "roll_deg": round(roll_deg, 2),
                        "pitch_deg": round(pitch_deg, 2),
                        "yaw_deg": round(yaw_deg, 2),
                        "roll_rad": round(roll, 4),
                        "pitch_rad": round(pitch, 4),
                        "yaw_rad": round(yaw, 4),
                    }
                )
                counter = "euler_frames"
            elif func == FUNC_REPORT_IMU_RAW and len(payload) >= 18:
                values = struct.unpack("<hhhhhhhhh", payload[:18])
                accel_ratio = 16.0 / 32767.0
                gyro_ratio = (2000.0 / 32767.0) * math.pi / 180.0
                mag_ratio = 800.0 / 32767.0
                updates.update(
                    {
                        "accel_g": {
                            "x": round(values[0] * accel_ratio, 3),
                            "y": round(values[1] * accel_ratio, 3),
                            "z": round(values[2] * accel_ratio, 3),
                        },
                        "gyro_rad_s": {
                            "x": round(values[3] * gyro_ratio, 4),
                            "y": round(values[4] * gyro_ratio, 4),
                            "z": round(values[5] * gyro_ratio, 4),
                        },
                        "mag_uT": {
                            "x": round(values[6] * mag_ratio, 2),
                            "y": round(values[7] * mag_ratio, 2),
                            "z": round(values[8] * mag_ratio, 2),
                        },
                    }
                )
                counter = "raw_frames"
            elif func == FUNC_REPORT_IMU_QUAT and len(payload) >= 16:
                qw, qx, qy, qz = struct.unpack("<ffff", payload[:16])
                updates["quat"] = {
                    "w": round(qw, 5),
                    "x": round(qx, 5),
                    "y": round(qy, 5),
                    "z": round(qz, 5),
                }
                counter = "quat_frames"
            elif func == FUNC_REPORT_BARO and len(payload) >= 16:
                height, temperature, pressure, _ = struct.unpack("<ffff", payload[:16])
                updates["baro"] = {
                    "height": round(height, 2),
                    "temperature": round(temperature, 2),
                    "pressure": round(pressure, 2),
                }
                counter = "baro_frames"
            else:
                counter = ""
        except Exception as exc:  # noqa: BLE001
            self._update(error=f"parse error: {exc}")
            return

        with self.lock:
            self.state["frames"] += 1
            if counter:
                self.state[counter] += 1
            self.state.update(updates)


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>机器狗总控台</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #0f1113;
      --surface: #171a1d;
      --surface-2: #202428;
      --surface-3: #111417;
      --line: #343a40;
      --text: #f2f5f4;
      --muted: #a4ada8;
      --cyan: #58c7c2;
      --green: #36c275;
      --yellow: #f0bd4f;
      --red: #ef5b5b;
      --shadow: 0 18px 48px rgba(0, 0, 0, .28);
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      min-height: 100vh;
      font-family: Inter, ui-sans-serif, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      background:
        radial-gradient(circle at 12% 0%, rgba(88, 199, 194, .12), transparent 28%),
        linear-gradient(180deg, #121518 0%, var(--bg) 62%);
      color: var(--text);
    }
    header {
      min-height: 76px;
      display: flex;
      justify-content: space-between;
      align-items: end;
      gap: 14px;
      padding: 16px 18px 12px;
      border-bottom: 1px solid var(--line);
      background: rgba(17, 20, 22, .92);
    }
    h1 {
      margin: 0;
      font-size: clamp(24px, 3vw, 34px);
      line-height: 1.05;
      letter-spacing: 0;
    }
    .sub {
      color: var(--muted);
      margin-top: 8px;
      font-size: 13px;
    }
    .links {
      display: flex;
      gap: 8px;
      flex-wrap: wrap;
      justify-content: flex-end;
    }
    a {
      min-height: 38px;
      display: inline-flex;
      align-items: center;
      border: 1px solid var(--line);
      border-radius: 999px;
      padding: 8px 12px;
      color: var(--text);
      text-decoration: none;
      background: var(--surface);
      font-size: 13px;
      white-space: nowrap;
    }
    a:hover { border-color: var(--cyan); }
    .grid {
      display: grid;
      grid-template-columns: minmax(330px, .72fr) minmax(520px, 1.1fr) minmax(300px, .52fr);
      gap: 12px;
      padding: 12px;
      height: calc(100vh - 76px);
      min-height: 690px;
    }
    section {
      min-width: 0;
      border: 1px solid var(--line);
      background: rgba(23, 26, 29, .94);
      border-radius: 8px;
      overflow: hidden;
      box-shadow: var(--shadow);
    }
    .framed {
      display: grid;
      grid-template-rows: auto 1fr;
    }
    .title {
      min-height: 46px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
      padding: 10px 12px;
      border-bottom: 1px solid var(--line);
      color: var(--muted);
      background: rgba(32, 36, 40, .62);
      font-size: 13px;
    }
    .title strong {
      color: var(--text);
      font-size: 15px;
    }
    .hint {
      display: inline-flex;
      align-items: center;
      gap: 7px;
      white-space: nowrap;
    }
    .dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: var(--green);
      box-shadow: 0 0 16px rgba(54, 194, 117, .42);
    }
    .dot.warn {
      background: var(--yellow);
      box-shadow: 0 0 16px rgba(240, 189, 79, .35);
    }
    .dot.bad {
      background: var(--red);
      box-shadow: 0 0 16px rgba(239, 91, 91, .35);
    }
    iframe {
      width: 100%;
      height: 100%;
      border: 0;
      background: #070909;
    }
    .attitude {
      display: grid;
      grid-template-rows: auto auto 1fr;
      min-height: 0;
    }
    .imu-status {
      display: flex;
      gap: 8px;
      flex-wrap: wrap;
      padding: 12px;
      border-bottom: 1px solid var(--line);
      background: rgba(17, 20, 23, .72);
    }
    .pill {
      display: inline-flex;
      align-items: center;
      gap: 7px;
      min-height: 30px;
      padding: 6px 9px;
      border: 1px solid var(--line);
      border-radius: 999px;
      color: var(--muted);
      background: var(--surface-2);
      font-size: 12px;
    }
    .scene-wrap {
      padding: 14px 16px 8px;
    }
    .scene {
      position: relative;
      height: 250px;
      border: 1px solid var(--line);
      border-radius: 8px;
      background:
        linear-gradient(rgba(88, 199, 194, .08) 1px, transparent 1px),
        linear-gradient(90deg, rgba(88, 199, 194, .08) 1px, transparent 1px),
        radial-gradient(circle at 50% 45%, rgba(88, 199, 194, .12), transparent 45%),
        #0a0d0f;
      background-size: 34px 34px, 34px 34px, auto, auto;
      perspective: 760px;
      overflow: hidden;
    }
    .horizon {
      position: absolute;
      left: 0;
      right: 0;
      top: 50%;
      border-top: 1px dashed rgba(240, 189, 79, .55);
    }
    .axis-label {
      position: absolute;
      color: var(--muted);
      font-size: 11px;
    }
    .axis-label.front { right: 14px; top: calc(50% - 18px); color: var(--yellow); }
    .axis-label.left { left: 14px; top: 16px; color: var(--cyan); }
    .axis-label.up { left: calc(50% + 8px); top: 12px; color: var(--green); }
    .dog-model {
      position: absolute;
      left: 50%;
      top: 50%;
      width: 155px;
      height: 82px;
      margin-left: -77px;
      margin-top: -41px;
      transform-style: preserve-3d;
      transform: rotateX(0deg) rotateY(0deg) rotateZ(0deg);
      transition: transform .04s linear;
    }
    .body {
      position: absolute;
      inset: 16px 10px;
      border: 1px solid rgba(88, 199, 194, .92);
      border-radius: 8px;
      background: linear-gradient(135deg, rgba(88, 199, 194, .42), rgba(54, 194, 117, .12));
      box-shadow: 0 18px 32px rgba(0, 0, 0, .34), inset 0 0 28px rgba(88, 199, 194, .16);
    }
    .nose {
      position: absolute;
      right: -13px;
      top: 30px;
      width: 0;
      height: 0;
      border-top: 11px solid transparent;
      border-bottom: 11px solid transparent;
      border-left: 18px solid var(--yellow);
      filter: drop-shadow(0 0 10px rgba(240, 189, 79, .3));
    }
    .leg {
      position: absolute;
      width: 11px;
      height: 36px;
      border-radius: 6px;
      background: #d7e3df;
      transform-origin: top center;
      opacity: .9;
    }
    .leg.fl { left: 26px; top: 58px; }
    .leg.fr { left: 26px; top: -12px; }
    .leg.rl { right: 26px; top: 58px; }
    .leg.rr { right: 26px; top: -12px; }
    .readouts {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 8px;
      padding: 8px 16px 12px;
    }
    .metric {
      min-width: 0;
      border: 1px solid var(--line);
      border-radius: 8px;
      background: var(--surface-3);
      padding: 10px;
    }
    .metric label {
      display: block;
      color: var(--muted);
      font-size: 12px;
      margin-bottom: 5px;
    }
    .metric strong {
      font-size: 20px;
      line-height: 1.1;
      color: var(--text);
      word-break: break-word;
    }
    .telemetry {
      padding: 0 16px 16px;
      display: grid;
      grid-template-columns: 1fr;
      gap: 10px;
      overflow: auto;
    }
    .data-row {
      display: grid;
      grid-template-columns: 96px 1fr;
      gap: 10px;
      border-bottom: 1px solid rgba(52, 58, 64, .7);
      padding-bottom: 8px;
      color: var(--muted);
      font-size: 13px;
    }
    .data-row b { color: var(--text); font-weight: 600; }
    @media (max-width: 1280px) {
      .grid {
        grid-template-columns: minmax(330px, .8fr) minmax(480px, 1.2fr);
        height: auto;
      }
      .attitude { min-height: 620px; }
    }
    @media (max-width: 980px) {
      header {
        align-items: stretch;
        flex-direction: column;
      }
      .links { justify-content: flex-start; }
      .grid {
        grid-template-columns: 1fr;
        height: auto;
      }
      .framed { height: 720px; }
    }
  </style>
</head>
<body>
  <header>
    <div>
      <h1>机器狗总控台</h1>
      <div class="sub">控制、实时雷达地图和 IMU 姿态集中显示；姿态数据来自 /dev/ttyCH341USB1。</div>
    </div>
    <div class="links">
      <a id="controlLink" target="_blank" rel="noreferrer">打开控制页</a>
      <a id="mapLink" target="_blank" rel="noreferrer">打开地图页</a>
    </div>
  </header>

  <main class="grid">
    <section class="framed">
      <div class="title">
        <strong>控制台</strong>
        <span class="hint"><span class="dot"></span>STAND / WALK / STOP</span>
      </div>
      <iframe id="controlFrame" title="机器狗控制台"></iframe>
    </section>

    <section class="framed">
      <div class="title">
        <strong>实时雷达地图</strong>
        <span class="hint"><span class="dot" id="mapDot"></span>/scan / /map</span>
      </div>
      <iframe id="mapFrame" title="实时雷达地图"></iframe>
    </section>

    <section class="attitude">
      <div class="title">
        <strong>IMU 姿态</strong>
        <span class="hint"><span class="dot warn" id="imuDot"></span><span id="imuStateText">waiting</span></span>
      </div>
      <div class="imu-status">
        <span class="pill" id="imuPort">串口 -</span>
        <span class="pill" id="imuAge">延迟 -</span>
        <span class="pill" id="imuFrames">帧数 -</span>
      </div>
      <div class="scene-wrap">
        <div class="scene">
          <div class="horizon"></div>
          <span class="axis-label front">X 前</span>
          <span class="axis-label left">Y 左</span>
          <span class="axis-label up">Z 上</span>
          <div class="dog-model" id="dogModel">
            <div class="body"></div>
            <div class="nose"></div>
            <div class="leg fl"></div>
            <div class="leg fr"></div>
            <div class="leg rl"></div>
            <div class="leg rr"></div>
          </div>
        </div>
      </div>
      <div class="readouts">
        <div class="metric"><label>Roll 横滚</label><strong id="rollValue">-</strong></div>
        <div class="metric"><label>Pitch 俯仰</label><strong id="pitchValue">-</strong></div>
        <div class="metric"><label>Yaw 航向</label><strong id="yawValue">-</strong></div>
      </div>
      <div class="telemetry">
        <div class="data-row"><span>加速度</span><b id="accelValue">-</b></div>
        <div class="data-row"><span>角速度</span><b id="gyroValue">-</b></div>
        <div class="data-row"><span>四元数</span><b id="quatValue">-</b></div>
        <div class="data-row"><span>气压/温度</span><b id="baroValue">-</b></div>
        <div class="data-row"><span>安全保护</span><b id="safetyValue">-</b></div>
        <div class="data-row"><span>里程计</span><b id="odomValue">-</b></div>
        <div class="data-row"><span>建图状态</span><b id="mappingValue">-</b></div>
        <div class="data-row"><span>状态</span><b id="imuError">等待 IMU 数据</b></div>
      </div>
    </section>
  </main>

  <script>
    const host = location.hostname || '192.168.2.62';
    const controlUrl = `http://${host}:8090`;
    const mapUrl = `http://${host}:8091`;
    document.getElementById('controlFrame').src = controlUrl;
    document.getElementById('mapFrame').src = mapUrl;
    document.getElementById('controlLink').href = controlUrl;
    document.getElementById('mapLink').href = mapUrl;

    const $ = (id) => document.getElementById(id);
    const fmt = (value, digits = 2, suffix = '') => {
      if (value === null || value === undefined || Number.isNaN(Number(value))) return '-';
      return `${Number(value).toFixed(digits)}${suffix}`;
    };
    const vec = (obj, digits = 3, suffix = '') => {
      if (!obj || obj.x === null || obj.y === null || obj.z === null) return '-';
      return `x ${fmt(obj.x, digits, suffix)} / y ${fmt(obj.y, digits, suffix)} / z ${fmt(obj.z, digits, suffix)}`;
    };

    function setDot(dot, state) {
      dot.classList.remove('warn', 'bad');
      if (state === 'warn') dot.classList.add('warn');
      if (state === 'bad') dot.classList.add('bad');
    }

    function renderImu(imu) {
      const ok = Boolean(imu.ok);
      setDot($('imuDot'), ok ? 'ok' : (imu.error ? 'bad' : 'warn'));
      $('imuStateText').textContent = ok ? 'online' : 'waiting';
      $('imuPort').textContent = `${imu.port || '-'} @ ${imu.baud || '-'}`;
      $('imuAge').textContent = `延迟 ${imu.age_s === null ? '-' : imu.age_s + 's'}`;
      $('imuFrames').textContent = `帧 ${imu.frames || 0}`;
      $('rollValue').textContent = fmt(imu.roll_deg, 2, '°');
      $('pitchValue').textContent = fmt(imu.pitch_deg, 2, '°');
      $('yawValue').textContent = fmt(imu.yaw_deg, 2, '°');
      $('accelValue').textContent = vec(imu.accel_g, 3, 'g');
      $('gyroValue').textContent = vec(imu.gyro_rad_s, 4, ' rad/s');
      const q = imu.quat || {};
      $('quatValue').textContent = q.w === null || q.w === undefined
        ? '-'
        : `w ${fmt(q.w, 4)} / x ${fmt(q.x, 4)} / y ${fmt(q.y, 4)} / z ${fmt(q.z, 4)}`;
      const b = imu.baro || {};
      $('baroValue').textContent = b.pressure === null || b.pressure === undefined
        ? '-'
        : `${fmt(b.pressure, 1, ' Pa')} / ${fmt(b.temperature, 1, '°C')}`;
      $('imuError').textContent = imu.error || `last ${imu.last_func || '-'}, bad checksum ${imu.bad_checksum || 0}`;

      const roll = Number(imu.roll_deg || 0);
      const pitch = Number(imu.pitch_deg || 0);
      const yaw = Number(imu.yaw_deg || 0);
      $('dogModel').style.transform =
        `rotateX(${-pitch}deg) rotateY(${roll}deg) rotateZ(${yaw}deg)`;
    }

    async function pollImu() {
      try {
        const res = await fetch('/api/imu', { cache: 'no-store' });
        renderImu(await res.json());
      } catch (err) {
        setDot($('imuDot'), 'bad');
        $('imuStateText').textContent = 'error';
        $('imuError').textContent = String(err);
      }
    }

    function startImuStream() {
      if (!window.EventSource) {
        setInterval(pollImu, 100);
        return;
      }
      const stream = new EventSource('/api/imu_stream');
      stream.onmessage = (event) => {
        try {
          renderImu(JSON.parse(event.data));
        } catch (err) {
          $('imuError').textContent = String(err);
        }
      };
      stream.onerror = () => {
        setDot($('imuDot'), 'warn');
        $('imuStateText').textContent = 'reconnecting';
      };
    }

    async function pollMapStatus() {
      try {
        const res = await fetch('/api/map_status', { cache: 'no-store' });
        const payload = await res.json();
        const status = payload.status || {};
        setDot($('mapDot'), status.scan_points > 0 ? 'ok' : 'warn');
        $('mappingValue').textContent =
          `scan ${status.scan_points || 0} 点 / map ${status.map_available ? '可用' : '等待'} / age ${status.map_age_s ?? '-' }s`;
      } catch (err) {
        setDot($('mapDot'), 'bad');
        $('mappingValue').textContent = String(err);
      }
    }

    async function pollSafetyAndOdom() {
      try {
        const [safetyRes, odomRes] = await Promise.all([
          fetch('/api/safety', { cache: 'no-store' }),
          fetch('/api/odom_status', { cache: 'no-store' })
        ]);
        const safetyPayload = await safetyRes.json();
        const safety = safetyPayload.status || {};
        $('safetyValue').textContent =
          `${safety.ok ? '允许' : '保护'} / ${safety.reason || '-'} / 倾角 ${safety.tilt_deg ?? '-'}° / 前方 ${safety.front_min_m ?? '-'}m`;
        const odomPayload = await odomRes.json();
        const odom = odomPayload.status || {};
        $('odomValue').textContent = odomPayload.ok
          ? `x ${odom.x}m / y ${odom.y}m / yaw ${odom.yaw_deg}° / 周期 ${odom.cycle_count}`
          : (odomPayload.error || '等待 /odom');
      } catch (err) {
        $('safetyValue').textContent = String(err);
        $('odomValue').textContent = '-';
      }
    }

    pollImu();
    startImuStream();
    pollMapStatus();
    pollSafetyAndOdom();
    setInterval(pollMapStatus, 1200);
    setInterval(pollSafetyAndOdom, 700);
  </script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    imu_reader: ImuReader | None = None

    def log_message(self, fmt: str, *args: Any) -> None:
        print("[%s] %s" % (self.log_date_time_string(), fmt % args))

    def _send_json(self, data: dict[str, Any]) -> None:
        raw = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _send_imu_stream(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()

        while True:
            if self.imu_reader is None:
                payload = {"ok": False, "error": "imu reader not configured"}
            else:
                payload = self.imu_reader.snapshot()
            raw = "data: " + json.dumps(payload, ensure_ascii=False) + "\n\n"
            try:
                self.wfile.write(raw.encode("utf-8"))
                self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                return
            time.sleep(0.05)

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path == "/api/imu":
            if self.imu_reader is None:
                self._send_json({"ok": False, "error": "imu reader not configured"})
            else:
                self._send_json(self.imu_reader.snapshot())
            return
        if path == "/api/imu_stream":
            self._send_imu_stream()
            return
        if path == "/api/map_status":
            try:
                with urlopen("http://127.0.0.1:8091/api/status", timeout=1.5) as response:
                    payload = json.loads(response.read().decode("utf-8"))
                self._send_json({"ok": True, "status": payload})
            except Exception as exc:  # noqa: BLE001 - show map service status in UI.
                self._send_json({"ok": False, "error": str(exc), "status": {}})
            return
        if path == "/api/safety":
            try:
                with urlopen("http://127.0.0.1:8090/api/safety", timeout=1.5) as response:
                    payload = json.loads(response.read().decode("utf-8"))
                self._send_json({"ok": True, "status": payload})
            except Exception as exc:  # noqa: BLE001 - show control service status in UI.
                self._send_json({"ok": False, "error": str(exc), "status": {}})
            return
        if path == "/api/odom_status":
            try:
                text = Path("/tmp/robot_manual_mapping_bridge_status.json").read_text(encoding="utf-8")
                payload = json.loads(text)
                age_s = round(time.time() - float(payload.get("updated_at", 0.0)), 2)
                payload["age_s"] = age_s
                self._send_json({"ok": age_s < 2.0, "status": payload})
            except Exception as exc:  # noqa: BLE001 - shown in UI.
                self._send_json({"ok": False, "error": str(exc), "status": {}})
            return
        if path == "/api/health":
            self._send_json({"ok": True})
            return
        if path not in ("/", "/index.html"):
            self.send_error(404)
            return
        raw = HTML.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8092)
    parser.add_argument("--imu-port", default="/dev/ttyCH341USB1")
    parser.add_argument("--imu-baud", type=int, default=115200)
    args = parser.parse_args()

    imu_reader = ImuReader(args.imu_port, args.imu_baud)
    imu_reader.start()
    Handler.imu_reader = imu_reader

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Robot dashboard: http://{args.host}:{args.port}")
    print(f"IMU reader: {args.imu_port} @ {args.imu_baud}")
    server.serve_forever()


if __name__ == "__main__":
    main()
