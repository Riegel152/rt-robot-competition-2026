#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Minimal RK3588 web controller for the quadruped.

It serves a local web page and sends the existing binary protocol to STM32:
AA 55 LEN CMD PAYLOAD CRC16_LE

Default serial port: /dev/ttyCH341USB0
Default listen address: 0.0.0.0:8080
"""

from __future__ import annotations

import argparse
import json
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import urlparse
from urllib.request import urlopen

import serial


CMD_SET_MOTION = 0x01
CMD_SET_STAND = 0x03
CMD_SET_CENTER = 0x04
CMD_PING = 0x05

DEFAULT_VX = 0.10
DEFAULT_SEND_INTERVAL_S = 0.20
TILE_GRIP_PERIOD_S = 5.20
DEFAULT_TILT_LIMIT_DEG = 18.0
DEFAULT_FRONT_STOP_M = 0.35
DEFAULT_FRONT_HALF_WIDTH_M = 0.22
DEFAULT_SAFETY_TIMEOUT_S = 0.18
DEFAULT_SAFETY_MONITOR_INTERVAL_S = 0.25
DEFAULT_IDLE_STOP_BURST = 6


def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def frame(cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([len(payload), cmd]) + payload
    return b"\xAA\x55" + body + struct.pack("<H", crc16_ibm(body))


def motion_payload(vx: float, wz: float = 0.0) -> bytes:
    return struct.pack("<fffff", float(vx), float(wz), 0.0, 0.0, 0.0)


class RobotController:
    def __init__(
        self,
        port: str,
        baud: int,
        safety_enabled: bool = True,
        tilt_limit_deg: float = DEFAULT_TILT_LIMIT_DEG,
        front_stop_m: float = DEFAULT_FRONT_STOP_M,
        front_half_width_m: float = DEFAULT_FRONT_HALF_WIDTH_M,
    ) -> None:
        self.port = port
        self.baud = baud
        self.safety_enabled = safety_enabled
        self.tilt_limit_deg = tilt_limit_deg
        self.front_stop_m = front_stop_m
        self.front_half_width_m = front_half_width_m
        self.serial_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.motion_thread: threading.Thread | None = None
        self.last_lines: list[str] = []
        self.last_error = ""
        self.last_event = "idle"
        self.last_safety: dict[str, Any] = {
            "enabled": safety_enabled,
            "ok": True,
            "reason": "init",
            "tilt_deg": None,
            "front_min_m": None,
            "tilt_limit_deg": tilt_limit_deg,
            "front_stop_m": front_stop_m,
        }
        self.running = False
        self.started_at = 0.0
        self.protection_active = False
        self.safety_monitor_thread = threading.Thread(
            target=self._safety_monitor,
            name="safety-monitor",
            daemon=True,
        )
        self.safety_monitor_thread.start()

    def _set_state(self, **kwargs: Any) -> None:
        with self.state_lock:
            for key, value in kwargs.items():
                setattr(self, key, value)

    def _append_lines(self, lines: list[str]) -> None:
        if not lines:
            return
        with self.state_lock:
            self.last_lines = (self.last_lines + lines)[-80:]

    def snapshot(self) -> dict[str, Any]:
        with self.state_lock:
            elapsed = 0.0
            if self.running and self.started_at > 0.0:
                elapsed = time.time() - self.started_at
            return {
                "port": self.port,
                "baud": self.baud,
                "running": self.running,
                "elapsed_s": round(elapsed, 2),
                "last_event": self.last_event,
                "last_error": self.last_error,
                "last_lines": list(self.last_lines[-20:]),
                "safety": dict(self.last_safety),
                "protection_active": self.protection_active,
            }

    def _fetch_json(self, url: str) -> dict[str, Any]:
        with urlopen(url, timeout=DEFAULT_SAFETY_TIMEOUT_S) as response:
            return json.loads(response.read().decode("utf-8"))

    def safety_snapshot(self) -> dict[str, Any]:
        result: dict[str, Any] = {
            "enabled": self.safety_enabled,
            "ok": True,
            "reason": "ok",
            "tilt_deg": None,
            "front_min_m": None,
            "tilt_limit_deg": self.tilt_limit_deg,
            "front_stop_m": self.front_stop_m,
        }
        if not self.safety_enabled:
            result["reason"] = "disabled"
            self._set_state(last_safety=result)
            return result

        try:
            imu = self._fetch_json("http://127.0.0.1:8092/api/imu")
            if imu.get("ok"):
                roll = abs(float(imu.get("roll_deg") or 0.0))
                pitch = abs(float(imu.get("pitch_deg") or 0.0))
                tilt = max(roll, pitch)
                result["tilt_deg"] = round(tilt, 2)
                if tilt >= self.tilt_limit_deg:
                    result["ok"] = False
                    result["reason"] = "tilt %.1fdeg >= %.1fdeg" % (tilt, self.tilt_limit_deg)
        except Exception as exc:  # noqa: BLE001 - safety status remains visible.
            result["imu_error"] = str(exc)

        try:
            scan = self._fetch_json("http://127.0.0.1:8091/api/scan")
            front_values = [
                float(p[0])
                for p in scan.get("points", [])
                if len(p) >= 2
                and float(p[0]) > 0.0
                and abs(float(p[1])) <= self.front_half_width_m
            ]
            if front_values:
                front_min = min(front_values)
                result["front_min_m"] = round(front_min, 3)
                if front_min <= self.front_stop_m:
                    result["ok"] = False
                    result["reason"] = "front obstacle %.2fm <= %.2fm" % (front_min, self.front_stop_m)
        except Exception as exc:  # noqa: BLE001 - safety status remains visible.
            result["scan_error"] = str(exc)

        self._set_state(last_safety=result)
        return result

    def _ensure_safe_for_motion(self) -> None:
        safety = self.safety_snapshot()
        if not safety.get("ok", True):
            raise RuntimeError("safety stop: " + str(safety.get("reason", "unsafe")))

    def _send_idle_stop_burst(self) -> None:
        zero = motion_payload(0.0, 0.0)
        for _ in range(DEFAULT_IDLE_STOP_BURST):
            self._exchange(frame(CMD_SET_MOTION, zero), read_s=0.0)
            time.sleep(0.04)

    def _safety_monitor(self) -> None:
        while True:
            time.sleep(DEFAULT_SAFETY_MONITOR_INTERVAL_S)
            try:
                safety = self.safety_snapshot()
                unsafe = bool(self.safety_enabled and not safety.get("ok", True))
                reason = str(safety.get("reason", "unsafe"))
                with self.state_lock:
                    was_protected = self.protection_active
                    is_running = self.running

                if unsafe:
                    self.stop_event.set()
                    if not was_protected:
                        self._set_state(
                            protection_active=True,
                            last_event="safety_protect",
                            last_error="safety stop: " + reason,
                        )
                        if not is_running:
                            self._send_idle_stop_burst()
                elif was_protected:
                    self._set_state(
                        protection_active=False,
                        last_event="safety_clear",
                        last_error="",
                    )
            except Exception as exc:  # noqa: BLE001 - keep monitor alive.
                self._set_state(last_error="safety monitor: " + str(exc))

    def _exchange(self, data: bytes, read_s: float = 0.0) -> list[str]:
        lines: list[str] = []
        with self.serial_lock:
            try:
                with serial.Serial(self.port, self.baud, timeout=0.05) as ser:
                    time.sleep(0.03)
                    ser.write(data)
                    ser.flush()
                    end = time.time() + read_s
                    while time.time() < end:
                        line = ser.readline().decode("utf-8", "replace").strip()
                        if line:
                            lines.append(line)
            except Exception as exc:  # noqa: BLE001 - show hardware error to UI.
                self._set_state(last_error=str(exc), last_event="serial_error")
                raise
        self._append_lines(lines)
        return lines

    def ping(self) -> list[str]:
        self._set_state(last_event="ping", last_error="")
        return self._exchange(frame(CMD_PING), read_s=1.2)

    def stand(self) -> list[str]:
        self.stop_event.set()
        self._set_state(last_event="stand", last_error="")
        return self._exchange(frame(CMD_SET_STAND), read_s=1.2)

    def center(self) -> list[str]:
        self.stop_event.set()
        self._set_state(last_event="center", last_error="")
        return self._exchange(frame(CMD_SET_CENTER), read_s=1.2)

    def stop(self) -> list[str]:
        self.stop_event.set()
        self._set_state(last_event="stop", last_error="")
        payload = motion_payload(0.0, 0.0)
        lines: list[str] = []
        for _ in range(14):
            lines.extend(self._exchange(frame(CMD_SET_MOTION, payload), read_s=0.03))
            time.sleep(0.05)
        self._set_state(running=False)
        return lines

    def walk(self, vx: float, duration_s: float) -> None:
        if duration_s <= 0.0:
            raise ValueError("duration_s must be positive")
        if duration_s > 60.0:
            raise ValueError("duration_s must be <= 60")
        if vx < -0.20 or vx > 0.20:
            raise ValueError("vx must be between -0.20 and 0.20")
        self._ensure_safe_for_motion()

        with self.state_lock:
            if self.running:
                raise RuntimeError("motion is already running")

        self.stop_event.clear()
        worker = threading.Thread(
            target=self._walk_worker,
            args=(float(vx), float(duration_s)),
            daemon=True,
        )
        self.motion_thread = worker
        worker.start()

    def _walk_worker(self, vx: float, duration_s: float) -> None:
        final_event = "walk_done"
        final_error = ""
        self._set_state(
            running=True,
            started_at=time.time(),
            last_event=f"walk vx={vx:.2f} duration={duration_s:.1f}s",
            last_error="",
        )
        payload = motion_payload(vx, 0.0)
        end = time.time() + duration_s
        try:
            while time.time() < end and not self.stop_event.is_set():
                safety = self.safety_snapshot()
                if not safety.get("ok", True):
                    final_event = "safety_stop"
                    final_error = "safety stop: " + str(safety.get("reason", "unsafe"))
                    self.stop_event.set()
                    self._set_state(last_error=final_error, last_event=final_event)
                    break
                self._exchange(frame(CMD_SET_MOTION, payload), read_s=0.02)
                time.sleep(DEFAULT_SEND_INTERVAL_S)
        except Exception as exc:  # noqa: BLE001
            final_event = "walk_error"
            final_error = str(exc)
            self._set_state(last_error=final_error, last_event=final_event)
        finally:
            zero = motion_payload(0.0, 0.0)
            for _ in range(16):
                try:
                    self._exchange(frame(CMD_SET_MOTION, zero), read_s=0.02)
                except Exception:
                    break
                time.sleep(0.05)
            self._set_state(running=False, last_event=final_event, last_error=final_error)


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>机器狗控制台</title>
  <style>
    :root {
      color-scheme: light dark;
      --bg: #101114;
      --panel: #1b1d22;
      --text: #f4f5f7;
      --muted: #a5acb8;
      --border: #30343c;
      --accent: #4ea1ff;
      --danger: #ff4d4d;
      --ok: #39c56a;
    }
    body {
      margin: 0;
      font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    main {
      width: min(920px, calc(100vw - 28px));
      margin: 24px auto;
    }
    h1 {
      font-size: 26px;
      margin: 0 0 8px;
    }
    .sub {
      color: var(--muted);
      margin-bottom: 20px;
    }
    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
      gap: 14px;
    }
    section {
      border: 1px solid var(--border);
      background: var(--panel);
      border-radius: 8px;
      padding: 16px;
    }
    h2 {
      font-size: 17px;
      margin: 0 0 12px;
    }
    button {
      appearance: none;
      border: 1px solid var(--border);
      color: var(--text);
      background: #242832;
      padding: 12px 14px;
      border-radius: 7px;
      font-size: 15px;
      font-weight: 650;
      cursor: pointer;
      min-height: 46px;
    }
    button:hover { border-color: var(--accent); }
    button.primary { background: #174979; border-color: #2d80c8; }
    button.danger { background: #7a1c1c; border-color: #bf3030; }
    button.ok { background: #1c6037; border-color: #2e9b56; }
    .buttons {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(128px, 1fr));
      gap: 10px;
    }
    label {
      display: grid;
      gap: 7px;
      margin-bottom: 12px;
      color: var(--muted);
      font-size: 14px;
    }
    input {
      min-height: 42px;
      border-radius: 7px;
      border: 1px solid var(--border);
      background: #12141a;
      color: var(--text);
      padding: 0 10px;
      font-size: 16px;
    }
    pre {
      min-height: 220px;
      overflow: auto;
      white-space: pre-wrap;
      border-radius: 7px;
      border: 1px solid var(--border);
      background: #0b0c10;
      padding: 12px;
      color: #dce3ed;
      font-size: 13px;
    }
    .status {
      display: flex;
      gap: 10px;
      flex-wrap: wrap;
      margin: 8px 0 14px;
    }
    .pill {
      border: 1px solid var(--border);
      border-radius: 999px;
      padding: 7px 10px;
      color: var(--muted);
    }
    .running { color: var(--ok); }
  </style>
</head>
<body>
  <main>
    <h1>机器狗控制台</h1>
    <div class="sub">当前推荐参数：瓷砖防滑版，vx=0.10，周期 5.4s。STOP 可随时中断正在运行的 walk。</div>

    <div class="grid">
      <section>
        <h2>基础控制</h2>
        <div class="buttons">
          <button onclick="post('/api/ping')">PING</button>
          <button class="ok" onclick="post('/api/stand')">STAND</button>
          <button onclick="post('/api/center')">CENTER</button>
          <button class="danger" onclick="post('/api/stop')">STOP</button>
        </div>
      </section>

      <section>
        <h2>行走</h2>
        <div class="buttons">
          <button class="primary" onclick="walk(5.2)">1 周期</button>
          <button class="primary" onclick="walk(15.6)">3 周期</button>
          <button class="primary" onclick="walk(26.0)">5 周期</button>
        </div>
        <div style="height:12px"></div>
        <label>vx
          <input id="vx" type="number" min="-0.2" max="0.2" step="0.01" value="0.10" />
        </label>
        <label>运行时间 秒
          <input id="duration" type="number" min="1" max="60" step="0.1" value="26.0" />
        </label>
        <button class="primary" style="width:100%" onclick="walkCustom()">自定义 WALK</button>
      </section>
    </div>

    <section style="margin-top:14px">
      <h2>状态</h2>
      <div class="status">
        <span class="pill" id="running">running: -</span>
        <span class="pill" id="elapsed">elapsed: -</span>
        <span class="pill" id="event">event: -</span>
      </div>
      <pre id="log"></pre>
    </section>
  </main>

  <script>
    async function post(path, body) {
      const res = await fetch(path, {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(body || {})
      });
      const data = await res.json();
      render(data.status || data);
      return data;
    }
    function walk(duration) {
      const vx = Number(document.getElementById('vx').value || 0.10);
      post('/api/walk', {vx, duration_s: duration});
    }
    function walkCustom() {
      const vx = Number(document.getElementById('vx').value || 0.10);
      const duration_s = Number(document.getElementById('duration').value || 5.2);
      post('/api/walk', {vx, duration_s});
    }
    async function refresh() {
      const res = await fetch('/api/status');
      render(await res.json());
    }
    function render(s) {
      document.getElementById('running').textContent = 'running: ' + s.running;
      document.getElementById('running').className = 'pill' + (s.running ? ' running' : '');
      document.getElementById('elapsed').textContent = 'elapsed: ' + s.elapsed_s + 's';
      document.getElementById('event').textContent = 'event: ' + s.last_event;
      const lines = [
        'port: ' + s.port + ' @ ' + s.baud,
        'error: ' + (s.last_error || '-'),
        '',
        ...(s.last_lines || [])
      ];
      document.getElementById('log').textContent = lines.join('\n');
    }
    setInterval(refresh, 700);
    refresh();
  </script>
</body>
</html>
"""


# Refreshed control console UI. Backend API paths stay unchanged.
HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>机器狗控制台</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #0f1113;
      --surface: #171a1d;
      --surface-2: #202428;
      --line: #343a40;
      --text: #f2f5f4;
      --muted: #a4ada8;
      --soft: #737d77;
      --green: #36c275;
      --green-2: #1f7a4a;
      --amber: #d8a53f;
      --amber-2: #6c5422;
      --red: #ff5c5c;
      --red-2: #8d2424;
      --cyan: #58c7c2;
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
    main {
      width: min(1120px, calc(100vw - 28px));
      margin: 18px auto;
      display: grid;
      gap: 14px;
    }
    header {
      display: flex;
      align-items: end;
      justify-content: space-between;
      gap: 16px;
      padding: 8px 2px 2px;
    }
    h1 {
      margin: 0;
      font-size: clamp(24px, 3vw, 34px);
      line-height: 1.05;
      letter-spacing: 0;
    }
    .sub {
      margin-top: 9px;
      color: var(--muted);
      font-size: 14px;
    }
    .top-status {
      display: flex;
      gap: 8px;
      flex-wrap: wrap;
      justify-content: flex-end;
    }
    .chip {
      min-height: 34px;
      display: inline-flex;
      align-items: center;
      gap: 8px;
      border: 1px solid var(--line);
      border-radius: 999px;
      padding: 7px 11px;
      color: var(--muted);
      background: rgba(23, 26, 29, .88);
      white-space: nowrap;
      font-size: 13px;
    }
    .dot {
      width: 8px;
      height: 8px;
      border-radius: 50%;
      background: var(--soft);
    }
    .chip.ok .dot { background: var(--green); }
    .chip.run .dot { background: var(--amber); }
    .chip.warn .dot { background: var(--amber); }
    .layout {
      display: grid;
      grid-template-columns: minmax(300px, .95fr) minmax(320px, 1.05fr);
      gap: 14px;
    }
    section {
      border: 1px solid var(--line);
      background: rgba(23, 26, 29, .94);
      border-radius: 8px;
      box-shadow: var(--shadow);
      min-width: 0;
    }
    .panel {
      padding: 16px;
      display: grid;
      gap: 14px;
    }
    h2 {
      margin: 0;
      font-size: 15px;
      color: #dce2df;
      font-weight: 720;
      letter-spacing: 0;
    }
    .button-grid {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: 10px;
    }
    .walk-grid {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 10px;
    }
    button {
      appearance: none;
      min-height: 48px;
      border: 1px solid var(--line);
      border-radius: 8px;
      padding: 11px 12px;
      color: var(--text);
      background: var(--surface-2);
      cursor: pointer;
      font-size: 14px;
      font-weight: 750;
      letter-spacing: 0;
      transition: transform .12s ease, border-color .12s ease, background .12s ease;
    }
    button:hover {
      transform: translateY(-1px);
      border-color: #6f7973;
    }
    button:active { transform: translateY(0); }
    button:disabled {
      cursor: not-allowed;
      opacity: .48;
      transform: none;
    }
    .primary {
      border-color: rgba(88, 199, 194, .6);
      background: linear-gradient(180deg, #1f5552, #183b39);
    }
    .ok {
      border-color: rgba(54, 194, 117, .58);
      background: linear-gradient(180deg, #235c3d, #1b3f2d);
    }
    .warn {
      border-color: rgba(216, 165, 63, .62);
      background: linear-gradient(180deg, #5d4820, #3c311e);
    }
    .danger {
      min-height: 58px;
      border-color: rgba(255, 92, 92, .78);
      background: linear-gradient(180deg, #922b2b, #5f2020);
      font-size: 18px;
    }
    .field-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
    }
    label {
      display: grid;
      gap: 7px;
      color: var(--muted);
      font-size: 13px;
    }
    input {
      width: 100%;
      min-height: 44px;
      border: 1px solid var(--line);
      border-radius: 8px;
      background: #101315;
      color: var(--text);
      padding: 0 11px;
      font-size: 16px;
      outline: none;
    }
    input:focus { border-color: var(--cyan); }
    .status-grid {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 10px;
    }
    .metric {
      border: 1px solid var(--line);
      border-radius: 8px;
      padding: 12px;
      background: #111416;
      min-height: 72px;
    }
    .metric span {
      display: block;
      color: var(--muted);
      font-size: 12px;
      margin-bottom: 8px;
    }
    .metric strong {
      display: block;
      font-size: 18px;
      overflow: hidden;
      text-overflow: ellipsis;
      white-space: nowrap;
    }
    pre {
      min-height: 236px;
      max-height: 360px;
      overflow: auto;
      margin: 0;
      white-space: pre-wrap;
      border-top: 1px solid var(--line);
      background: #090b0c;
      padding: 14px 16px;
      color: #d7dfdc;
      font-size: 12px;
      line-height: 1.55;
    }
    .log-head {
      padding: 14px 16px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
    }
    .error {
      color: #ffb4b4;
    }
    @media (max-width: 820px) {
      header, .layout { grid-template-columns: 1fr; }
      header { align-items: stretch; }
      .top-status { justify-content: flex-start; }
      .layout { display: grid; }
      .field-grid, .status-grid, .walk-grid { grid-template-columns: 1fr; }
    }
  </style>
</head>
<body>
  <main>
    <header>
      <div>
        <h1>机器狗控制台</h1>
        <div class="sub">IK 对角步态 · vx 0.10 · 周期 5.2s · 串口 /dev/ttyCH341USB0</div>
      </div>
      <div class="top-status">
        <span class="chip" id="runChip"><span class="dot"></span><span id="runText">idle</span></span>
        <span class="chip"><span class="dot"></span><span id="portText">serial -</span></span>
      </div>
    </header>

    <div class="layout">
      <section class="panel">
        <h2>系统控制</h2>
        <div class="button-grid">
          <button onclick="post('/api/ping')">PING</button>
          <button class="ok" onclick="post('/api/stand')">STAND</button>
          <button class="warn" onclick="post('/api/center')">CENTER</button>
          <button class="danger" onclick="post('/api/stop')">STOP</button>
        </div>

        <h2>行走控制</h2>
        <div class="walk-grid">
          <button class="primary" onclick="walk(5.2)">1 周期</button>
          <button class="primary" onclick="walk(15.6)">3 周期</button>
          <button class="primary" onclick="walk(26.0)">5 周期</button>
        </div>
        <div class="field-grid">
          <label>速度 vx
            <input id="vx" type="number" min="-0.2" max="0.2" step="0.01" value="0.10" />
          </label>
          <label>运行时间 s
            <input id="duration" type="number" min="1" max="60" step="0.1" value="26.0" />
          </label>
        </div>
        <button class="primary" onclick="walkCustom()">WALK</button>
      </section>

      <section>
        <div class="panel">
          <h2>运行状态</h2>
          <div class="status-grid">
            <div class="metric"><span>Running</span><strong id="runningValue">-</strong></div>
            <div class="metric"><span>Elapsed</span><strong id="elapsedValue">-</strong></div>
            <div class="metric"><span>Last Event</span><strong id="eventValue">-</strong></div>
          </div>
          <div class="metric"><span>Error</span><strong id="errorValue">-</strong></div>
        </div>
        <div class="log-head">
          <h2>串口日志</h2>
          <span class="chip"><span class="dot"></span><span id="baudText">115200</span></span>
        </div>
        <pre id="log"></pre>
      </section>
    </div>
  </main>

  <script>
    async function post(path, body) {
      const res = await fetch(path, {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(body || {})
      });
      const data = await res.json();
      render(data.status || data);
      return data;
    }
    function walk(duration) {
      const vx = Number(document.getElementById('vx').value || 0.10);
      post('/api/walk', {vx, duration_s: duration});
    }
    function walkCustom() {
      const vx = Number(document.getElementById('vx').value || 0.10);
      const duration_s = Number(document.getElementById('duration').value || 5.2);
      post('/api/walk', {vx, duration_s});
    }
    async function refresh() {
      try {
        const res = await fetch('/api/status');
        render(await res.json());
      } catch (err) {
        document.getElementById('errorValue').textContent = String(err);
      }
    }
    function render(s) {
      const running = Boolean(s.running);
      const unsafe = Boolean(s.safety && s.safety.enabled && !s.safety.ok);
      const runChip = document.getElementById('runChip');
      runChip.className = 'chip ' + (unsafe ? 'warn' : (running ? 'run' : 'ok'));
      document.getElementById('runText').textContent = unsafe ? 'protected' : (running ? 'running' : 'idle');
      document.getElementById('runningValue').textContent = running ? 'true' : 'false';
      document.getElementById('elapsedValue').textContent = (s.elapsed_s ?? 0) + 's';
      document.getElementById('eventValue').textContent = s.last_event || '-';
      document.getElementById('errorValue').textContent = s.last_error || '-';
      document.getElementById('errorValue').className = s.last_error ? 'error' : '';
      document.getElementById('portText').textContent = s.port || 'serial -';
      document.getElementById('baudText').textContent = String(s.baud || 115200);
      const lines = [
        'port: ' + (s.port || '-') + ' @ ' + (s.baud || '-'),
        'event: ' + (s.last_event || '-'),
        'error: ' + (s.last_error || '-'),
        'safety: ' + ((s.safety && s.safety.ok) ? 'ok' : 'warn') + ' / ' + ((s.safety && s.safety.reason) || '-'),
        'tilt: ' + ((s.safety && s.safety.tilt_deg !== null) ? s.safety.tilt_deg + 'deg' : '-'),
        'front: ' + ((s.safety && s.safety.front_min_m !== null) ? s.safety.front_min_m + 'm' : '-'),
        '',
        ...(s.last_lines || [])
      ];
      document.getElementById('log').textContent = lines.join('\n');
      document.querySelectorAll('button').forEach((button) => {
        const action = button.getAttribute('onclick') || '';
        if (action.includes('walk')) button.disabled = unsafe || running;
      });
    }
    setInterval(refresh, 700);
    refresh();
  </script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    controller: RobotController

    def log_message(self, fmt: str, *args: Any) -> None:
        print("[%s] %s" % (self.log_date_time_string(), fmt % args))

    def _send_json(self, data: dict[str, Any], status: int = 200) -> None:
        raw = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path == "/":
            raw = HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return
        if path == "/api/status":
            self.controller.safety_snapshot()
            self._send_json(self.controller.snapshot())
            return
        if path == "/api/safety":
            self._send_json(self.controller.safety_snapshot())
            return
        self.send_error(404)

    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        try:
            if path == "/api/ping":
                lines = self.controller.ping()
                self._send_json({"ok": True, "lines": lines, "status": self.controller.snapshot()})
                return
            if path == "/api/stand":
                lines = self.controller.stand()
                self._send_json({"ok": True, "lines": lines, "status": self.controller.snapshot()})
                return
            if path == "/api/center":
                lines = self.controller.center()
                self._send_json({"ok": True, "lines": lines, "status": self.controller.snapshot()})
                return
            if path == "/api/stop":
                lines = self.controller.stop()
                self._send_json({"ok": True, "lines": lines, "status": self.controller.snapshot()})
                return
            if path == "/api/walk":
                body = self._read_json()
                vx = float(body.get("vx", DEFAULT_VX))
                duration_s = float(body.get("duration_s", TILE_GRIP_PERIOD_S))
                self.controller.walk(vx=vx, duration_s=duration_s)
                self._send_json({"ok": True, "status": self.controller.snapshot()})
                return
            self.send_error(404)
        except Exception as exc:  # noqa: BLE001 - return readable UI error.
            self.controller._set_state(last_error=str(exc))
            self._send_json({"ok": False, "error": str(exc), "status": self.controller.snapshot()}, status=400)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--serial", default="/dev/ttyCH341USB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--disable-safety", action="store_true")
    parser.add_argument("--tilt-limit-deg", type=float, default=DEFAULT_TILT_LIMIT_DEG)
    parser.add_argument("--front-stop-m", type=float, default=DEFAULT_FRONT_STOP_M)
    args = parser.parse_args()

    Handler.controller = RobotController(
        args.serial,
        args.baud,
        safety_enabled=not args.disable_safety,
        tilt_limit_deg=args.tilt_limit_deg,
        front_stop_m=args.front_stop_m,
    )
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Robot web control: http://{args.host}:{args.port}")
    print(f"Serial: {args.serial} @ {args.baud}")
    server.serve_forever()


if __name__ == "__main__":
    main()
