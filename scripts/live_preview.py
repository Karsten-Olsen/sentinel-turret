"""Full-stack live MJPEG preview, Kalman + 100 Hz PID tracker, 2D RANSAC Radar & Oscilloscope HUD.

Run on Raspberry Pi 5 and open http://192.168.1.138:8000 from your Tower or Mac.
Wires together all 5 verified Sentinel-Turret modules with live engineering visualizations:
  1. ONNX Runtime INT8 YuNet face detector + RuntimeMonitor drift guard (EXP-003)
  2. Calibrated Logitech C922 Brown-Conrady pinhole model (EXP-004)
  3. World-frame 2D Constant-Velocity Kalman filter with live q slider & oscilloscope (EXP-002)
  4. 1D RANSAC LiDAR sector depth fusion + live 2D polar radar (inliers vs outliers) (EXP-004)
  5. 100 Hz ESP32-S3 closed-loop PID / Bang-Bang over Packed Binary CRC-8 + live gains (EXP-001/005)
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
from collections import deque
from collections.abc import Callable
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

# Allow running directly from repo root without editable install of sentinel_ai.
REPO_ROOT = Path(__file__).resolve().parents[1]
AI_SRC = REPO_ROOT / "ai_service" / "src"
if str(AI_SRC) not in sys.path:
    sys.path.insert(0, str(AI_SRC))

from sentinel_ai.monitor import RuntimeMonitor
from sentinel_ai.rplidar_a1 import LidarSample, RplidarReader, sector_median_distance_m
from sentinel_ai.tracker_pipeline import (
    MODE_BANG_BANG,
    MODE_PID,
    CameraIntrinsics,
    KalmanFilter2D,
    classify_lidar_radar_points,
    decode_tlm_stream,
    decode_yunet_ort,
    encode_cmd_binary,
    ransac_sector_depth_m,
)

HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <title>Sentinel Turret — Engineering HUD</title>
  <style>
    * { box-sizing: border-box; }
    body { font-family: system-ui, sans-serif; background: #0b1120; color: #e2e8f0; margin: 0; padding: 14px; }
    .wrap { max-width: 1220px; margin: 0 auto; }
    h1 { font-size: 17px; margin: 0 0 10px; display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; }
    .badge { font-size: 12px; background: #1e293b; border: 1px solid #334155; padding: 4px 10px; border-radius: 999px; }
    .badge.warn { background: #7f1d1d; border-color: #ef4444; color: #fecaca; }
    .badge.mid { background: #78350f; border-color: #f59e0b; color: #fde68a; }
    .badge.ok { background: #14532d; border-color: #22c55e; color: #bbf7d0; }
    .grid { display: grid; grid-template-columns: minmax(0, 1.35fr) minmax(330px, 0.95fr); gap: 12px; align-items: start; }
    @media (max-width: 960px) { .grid { grid-template-columns: 1fr; } }
    .card { background: #131c31; border: 1px solid #26344d; border-radius: 9px; padding: 10px 12px; margin-bottom: 10px; }
    .card h2 { font-size: 13px; text-transform: uppercase; letter-spacing: 0.05em; color: #94a3b8;
               margin: 0 0 8px; display: flex; justify-content: space-between; align-items: center; }
    img.stream { width: 100%; border-radius: 8px; border: 1px solid #334155; background: #020617; display: block; }
    canvas { width: 100%; display: block; border-radius: 6px; background: #060b16; border: 1px solid #1e293b; }
    .controls { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; }
    button { background: #2563eb; color: #fff; border: none; padding: 7px 12px; border-radius: 6px;
             font-weight: 600; cursor: pointer; font-size: 12.5px; }
    button:hover { background: #1d4ed8; }
    button.track-on { background: #16a34a; }
    button.track-on:hover { background: #15803d; }
    button.danger { background: #b91c1c; }
    button.danger:hover { background: #991b1b; }
    button.demo-on { background: #7c3aed; }
    button.demo-on:hover { background: #6d28d9; }
    button.preset { background: #1e293b; border: 1px solid #3b4f70; color: #cbd5e1; padding: 5px 9px; font-size: 11.5px; }
    button.preset:hover { background: #334155; color: #fff; }
    select { background: #0f172a; color: #e2e8f0; border: 1px solid #475569; border-radius: 6px; padding: 5px 8px; font-size: 12.5px; }
    label { font-size: 12.5px; display: flex; align-items: center; gap: 6px; }
    .slider-row { display: grid; grid-template-columns: 92px 1fr 56px; align-items: center; gap: 8px; margin: 5px 0; font-size: 12.5px; }
    input[type="range"] { width: 100%; accent-color: #38bdf8; }
    .mono { font-family: ui-monospace, monospace; font-size: 12px; color: #93c5fd; }
    .legend { font-size: 11.5px; color: #94a3b8; margin-top: 6px; display: flex; gap: 12px; flex-wrap: wrap; }
  </style>
</head>
<body>
  <div class="wrap">
    <h1>
      <span>Sentinel Turret — Live Engineering Ground Station</span>
      <span id="telemetry" class="badge mono">connecting...</span>
    </h1>

    <div class="grid">
      <!-- LEFT COLUMN: CAMERA + CONTROLS -->
      <div>
        <img class="stream" src="/stream.mjpg" alt="Live camera stream" />
        <div class="legend" style="margin-bottom:10px;">
          <span><b style="color:#facc15">Yellow box:</b> Raw AI face</span>
          <span><b style="color:#4ade80">Green ring + arrow:</b> Kalman prediction &amp; speed</span>
          <span><b style="color:#38bdf8">Cyan tag:</b> 1D RANSAC LiDAR depth</span>
        </div>

        <div class="card">
          <div class="controls">
            <button id="trackBtn" type="button" onclick="toggleTrack()">Face Track: OFF</button>
            <label>
              Control:
              <select id="ctrlMode" onchange="updateTrackCfg()">
                <option value="pid" selected>PID 100 Hz (Binary CRC-8)</option>
                <option value="bangbang">Bang-Bang 100 Hz (Hysteresis)</option>
              </select>
            </label>
            <label><input id="kalmanOn" type="checkbox" checked onchange="updateTrackCfg()" /> Kalman</label>
            <label><input id="flipPan" type="checkbox" onchange="updateTrackCfg()" /> Flip Pan</label>
            <label><input id="flipTilt" type="checkbox" onchange="updateTrackCfg()" /> Flip Tilt</label>
            <button type="button" class="danger" onclick="testWatchdog()">Test Watchdog (500ms)</button>
            <span id="trackStatus" class="mono">Idle</span>
          </div>
        </div>

        <div class="card">
          <div class="controls">
            <button type="button" onclick="homeServos()">HOME (90°, 90°)</button>
            <button id="demoBtn" type="button" onclick="toggleDemoSweep()">Demo Sweep (10s)</button>
            <label>
              Pan:
              <input id="panSlider" type="range" min="20" max="160" step="1" value="90" style="width:120px"
                     oninput="onServoSlide()" onchange="sendServo(true)" />
              <span id="panVal" class="mono">90°</span>
            </label>
            <label>
              Tilt:
              <input id="tiltSlider" type="range" min="40" max="140" step="1" value="90" style="width:110px"
                     oninput="onServoSlide()" onchange="sendServo(true)" />
              <span id="tiltVal" class="mono">90°</span>
            </label>
            <span id="mcuStatus" class="mono">MCU: ...</span>
          </div>
        </div>

        <div class="card">
          <div class="controls">
            <button type="button" onclick="captureFrame()">Capture Chessboard</button>
            <span id="capCount" class="mono">Saved: 0</span>
            <label>
              Focus:
              <input id="focusSlider" type="range" min="0" max="250" step="5" value="__FOCUS__" style="width:110px"
                     oninput="document.getElementById('focusVal').textContent=this.value"
                     onchange="setFocus(this.value)" />
              <span id="focusVal" class="mono">__FOCUS__</span>
            </label>
            <span id="aiBadge" class="badge mono">AI: ...</span>
            <span id="tempBadge" class="badge mono">CPU: ...</span>
          </div>
        </div>
      </div>

      <!-- RIGHT COLUMN: RADAR + OSCILLOSCOPE + LIVE TUNING LAB -->
      <div>
        <div class="card">
          <h2>
            <span>2D RPLIDAR A1 + RANSAC Radar</span>
            <span id="radarInfo" class="mono">Z = n/a</span>
          </h2>
          <canvas id="radarCanvas" width="420" height="250"></canvas>
          <div class="legend">
            <span><b style="color:#4ade80">● Green:</b> RANSAC inliers (target)</span>
            <span><b style="color:#f87171">● Red:</b> Rejected wall/clutter</span>
            <span><b style="color:#38bdf8">▲ Cone:</b> Turret pan aim</span>
          </div>
        </div>

        <div class="card">
          <h2>
            <span>Live Oscilloscope (4s Window)</span>
            <span id="scopeInfo" class="mono">v_pan = 0.0°/s</span>
          </h2>
          <canvas id="scopeCanvas" width="420" height="165"></canvas>
          <div class="legend">
            <span><b style="color:#facc15">━ Raw AI err (°)</b></span>
            <span><b style="color:#4ade80">━ Kalman err (°)</b></span>
            <span><b style="color:#60a5fa">━ Turret Pan − 90°</b></span>
          </div>
        </div>

        <div class="card">
          <h2>
            <span>Live Tuning Lab (Break It to Own It)</span>
            <span id="gainsStatus" class="mono">Kp=175 Kd=10 q=4000</span>
          </h2>
          <div class="slider-row">
            <span>PID Kp (speed)</span>
            <input id="kpSlider" type="range" min="20" max="400" step="5" value="175"
                   oninput="onGainInput()" onchange="pushGains()" />
            <span id="kpVal" class="mono">175</span>
          </div>
          <div class="slider-row">
            <span>PID Ki (steady)</span>
            <input id="kiSlider" type="range" min="0" max="60" step="1" value="0"
                   oninput="onGainInput()" onchange="pushGains()" />
            <span id="kiVal" class="mono">0</span>
          </div>
          <div class="slider-row">
            <span>PID Kd (brake)</span>
            <input id="kdSlider" type="range" min="0" max="35" step="1" value="10"
                   oninput="onGainInput()" onchange="pushGains()" />
            <span id="kdVal" class="mono">10</span>
          </div>
          <div class="slider-row">
            <span>Kalman q</span>
            <input id="qSlider" type="range" min="1.3" max="4.9" step="0.05" value="3.60"
                   oninput="onGainInput()" onchange="pushGains()" />
            <span id="qVal" class="mono">4000</span>
          </div>
          <div class="controls" style="margin-top:8px;">
            <button type="button" class="preset" onclick="applyPreset(175,0,10,4000)">Default Smooth</button>
            <button type="button" class="preset" onclick="applyPreset(360,0,0,4000)">Lab: Overshoot!</button>
            <button type="button" class="preset" onclick="applyPreset(175,0,10,40)">Lab: Laggy KF</button>
            <button type="button" class="preset" onclick="applyPreset(175,0,10,60000)">Lab: Jittery KF</button>
          </div>
        </div>
      </div>
    </div>
  </div>
  <script>
    let lastServoSend = 0;
    let faceTrackOn = false;

    function sliderToQ() {
      const exp = parseFloat(document.getElementById('qSlider').value);
      return Math.round(Math.pow(10, exp));
    }
    function onGainInput() {
      const kp = document.getElementById('kpSlider').value;
      const ki = document.getElementById('kiSlider').value;
      const kd = document.getElementById('kdSlider').value;
      const q = sliderToQ();
      document.getElementById('kpVal').textContent = kp;
      document.getElementById('kiVal').textContent = ki;
      document.getElementById('kdVal').textContent = kd;
      document.getElementById('qVal').textContent = q;
    }
    async function pushGains() {
      const kp = document.getElementById('kpSlider').value;
      const ki = document.getElementById('kiSlider').value;
      const kd = document.getElementById('kdSlider').value;
      const q = sliderToQ();
      onGainInput();
      const r = await fetch(`/gains?kp=${kp}&ki=${ki}&kd=${kd}&q=${q}`, { method: 'POST' });
      const d = await r.json();
      document.getElementById('gainsStatus').textContent =
        `Kp=${d.kp.toFixed(0)} Ki=${d.ki.toFixed(0)} Kd=${d.kd.toFixed(0)} q=${Math.round(d.q)}`;
    }
    function applyPreset(kp, ki, kd, q) {
      document.getElementById('kpSlider').value = kp;
      document.getElementById('kiSlider').value = ki;
      document.getElementById('kdSlider').value = kd;
      document.getElementById('qSlider').value = Math.log10(q).toFixed(2);
      pushGains();
    }

    async function toggleTrack() {
      faceTrackOn = !faceTrackOn;
      await updateTrackCfg();
    }
    async function updateTrackCfg() {
      const fp = document.getElementById('flipPan').checked ? 1 : 0;
      const ft = document.getElementById('flipTilt').checked ? 1 : 0;
      const kf = document.getElementById('kalmanOn').checked ? 1 : 0;
      const mode = document.getElementById('ctrlMode').value;
      const en = faceTrackOn ? 1 : 0;
      const r = await fetch(
        `/track?enable=${en}&flip_pan=${fp}&flip_tilt=${ft}&kalman=${kf}&mode=${encodeURIComponent(mode)}`,
        { method: 'POST' }
      );
      const d = await r.json();
      syncTrackUi(d.face_track, d.face_locked, d.watchdog_tripped);
    }
    async function testWatchdog() {
      const r = await fetch('/watchdog_test', { method: 'POST' });
      const d = await r.json();
      document.getElementById('trackStatus').textContent = d.message;
    }
    async function toggleDemoSweep() {
      const r = await fetch('/demo_sweep', { method: 'POST' });
      const d = await r.json();
      syncDemoUi(d.demo_active);
    }
    function syncDemoUi(active) {
      const btn = document.getElementById('demoBtn');
      btn.textContent = active ? 'Stop Sweep' : 'Demo Sweep (10s)';
      btn.className = active ? 'demo-on' : '';
    }
    function syncTrackUi(enabled, locked, wd) {
      faceTrackOn = enabled;
      const btn = document.getElementById('trackBtn');
      btn.textContent = enabled ? 'Face Track: ON' : 'Face Track: OFF';
      btn.className = enabled ? 'track-on' : '';
      if (wd) {
        document.getElementById('trackStatus').textContent = 'WATCHDOG TRIPPED -> HOMING';
      } else {
        document.getElementById('trackStatus').textContent =
          !enabled ? 'Idle' : (locked ? 'LOCKED (100Hz Binary)' : 'Searching...');
      }
    }
    function onServoSlide() {
      if (faceTrackOn) { faceTrackOn = false; updateTrackCfg(); }
      document.getElementById('panVal').textContent = document.getElementById('panSlider').value + '°';
      document.getElementById('tiltVal').textContent = document.getElementById('tiltSlider').value + '°';
      sendServo(false);
    }
    async function sendServo(force) {
      const now = performance.now();
      if (!force && now - lastServoSend < 40) return;
      lastServoSend = now;
      const pan = document.getElementById('panSlider').value;
      const tilt = document.getElementById('tiltSlider').value;
      const r = await fetch(`/servo?pan=${encodeURIComponent(pan)}&tilt=${encodeURIComponent(tilt)}`, { method: 'POST' });
      const d = await r.json();
      document.getElementById('mcuStatus').textContent = d.connected ? `MCU: P${d.pan.toFixed(0)}° T${d.tilt.toFixed(0)}°` : 'MCU: disconnected';
    }
    async function homeServos() {
      if (faceTrackOn) { faceTrackOn = false; await updateTrackCfg(); }
      document.getElementById('panSlider').value = 90;
      document.getElementById('tiltSlider').value = 90;
      document.getElementById('panVal').textContent = '90°';
      document.getElementById('tiltVal').textContent = '90°';
      const r = await fetch('/home', { method: 'POST' });
      const d = await r.json();
      document.getElementById('mcuStatus').textContent = d.connected ? 'MCU: HOME (90°, 90°)' : 'MCU: disconnected';
    }
    async function captureFrame() {
      const r = await fetch('/capture', { method: 'POST' });
      const d = await r.json();
      document.getElementById('capCount').textContent = 'Saved: ' + d.count + ' (' + d.file + ')';
    }
    async function setFocus(val) {
      await fetch('/focus?val=' + encodeURIComponent(val), { method: 'POST' });
    }

    function drawRadar(data) {
      const cv = document.getElementById('radarCanvas');
      const ctx = cv.getContext('2d');
      const W = cv.width, H = cv.height;
      ctx.clearRect(0, 0, W, H);
      const cx = W * 0.5, cy = H * 0.62;
      const maxR = 4.0;
      const scale = Math.min(W * 0.45, H * 0.54) / maxR;

      // Range rings (1m, 2m, 3m, 4m)
      ctx.strokeStyle = '#1e293b';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#475569';
      ctx.font = '10px ui-monospace, monospace';
      for (let m = 1; m <= 4; m++) {
        ctx.beginPath();
        ctx.arc(cx, cy, m * scale, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillText(m + 'm', cx + 4, cy - m * scale + 10);
      }
      // Crosshair axes (0 deg = UP = front)
      ctx.beginPath();
      ctx.moveTo(cx - maxR * scale, cy); ctx.lineTo(cx + maxR * scale, cy);
      ctx.moveTo(cx, cy - maxR * scale); ctx.lineTo(cx, cy + maxR * scale * 0.65);
      ctx.stroke();

      // Look-cone (+/- 8 deg around cone_deg; 0 deg = UP, +deg = clockwise/right)
      const coneRad = (data.cone_deg - 90) * Math.PI / 180;
      const halfCone = 8 * Math.PI / 180;
      ctx.fillStyle = 'rgba(56, 189, 248, 0.14)';
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, maxR * scale, coneRad - halfCone, coneRad + halfCone);
      ctx.closePath();
      ctx.fill();
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
      ctx.stroke();

      // Plot LiDAR points
      const pts = data.radar || [];
      for (let i = 0; i < pts.length; i++) {
        const ang = (pts[i][0] - 90) * Math.PI / 180;
        const dist = Math.min(maxR, pts[i][1]);
        const cls = pts[i][2];
        const px = cx + Math.cos(ang) * dist * scale;
        const py = cy + Math.sin(ang) * dist * scale;
        if (cls === 1) {
          ctx.fillStyle = '#4ade80';
          ctx.beginPath(); ctx.arc(px, py, 3.2, 0, Math.PI * 2); ctx.fill();
        } else if (cls === 2) {
          ctx.fillStyle = '#f87171';
          ctx.beginPath(); ctx.arc(px, py, 3.0, 0, Math.PI * 2); ctx.fill();
        } else {
          ctx.fillStyle = 'rgba(148, 163, 184, 0.45)';
          ctx.fillRect(px - 1, py - 1, 2.2, 2.2);
        }
      }

      // RANSAC consensus arc marker
      if (data.ransac_depth_m !== null && data.ransac_depth_m <= maxR) {
        ctx.strokeStyle = '#4ade80';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.arc(cx, cy, data.ransac_depth_m * scale, coneRad - halfCone, coneRad + halfCone);
        ctx.stroke();
      }

      // Turret origin dot
      ctx.fillStyle = '#38bdf8';
      ctx.beginPath(); ctx.arc(cx, cy, 4, 0, Math.PI * 2); ctx.fill();

      document.getElementById('radarInfo').textContent =
        data.ransac_depth_m !== null
          ? `Z = ${data.ransac_depth_m.toFixed(2)}m (${data.ransac_inliers}/${data.ransac_total} inliers)`
          : 'Z = n/a';
    }

    function drawScope(data) {
      const cv = document.getElementById('scopeCanvas');
      const ctx = cv.getContext('2d');
      const W = cv.width, H = cv.height;
      ctx.clearRect(0, 0, W, H);
      const midY = H * 0.5;
      const maxDeg = 35.0;
      const yOf = (deg) => midY - Math.max(-1, Math.min(1, deg / maxDeg)) * (H * 0.42);

      // Grid lines (+20, 0, -20 deg)
      ctx.strokeStyle = '#1e293b';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#64748b';
      ctx.font = '10px ui-monospace, monospace';
      for (const d of [-20, 0, 20]) {
        const y = yOf(d);
        ctx.beginPath();
        if (d === 0) ctx.setLineDash([4, 4]); else ctx.setLineDash([]);
        ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
        ctx.fillText((d > 0 ? '+' : '') + d + '°', 4, y - 2);
      }
      ctx.setLineDash([]);

      const tr = data.trace || [];
      if (tr.length < 2) return;
      const tEnd = tr[tr.length - 1][0];
      const windowS = 4.0;
      const xOf = (t) => W - ((tEnd - t) / windowS) * W;

      function plotSeries(idx, color, width, offset) {
        ctx.strokeStyle = color;
        ctx.lineWidth = width;
        ctx.beginPath();
        let started = false;
        for (let i = 0; i < tr.length; i++) {
          const v = tr[i][idx];
          if (v === null || v === undefined) { started = false; continue; }
          const x = xOf(tr[i][0]);
          const y = yOf(v + offset);
          if (!started) { ctx.moveTo(x, y); started = true; } else { ctx.lineTo(x, y); }
        }
        ctx.stroke();
      }

      // Blue: turret pan - 90 deg, Yellow: raw AI err, Green: Kalman err
      plotSeries(3, 'rgba(96, 165, 250, 0.75)', 1.5, -90.0);
      plotSeries(1, 'rgba(250, 204, 21, 0.85)', 1.6, 0.0);
      plotSeries(2, '#4ade80', 2.2, 0.0);

      document.getElementById('scopeInfo').textContent =
        `v_pan = ${data.kf_vx_deg_s.toFixed(1)}°/s | Pan = ${data.pan_deg.toFixed(1)}°`;
    }

    async function pollTelemetry() {
      try {
        const r = await fetch('/telemetry');
        const d = await r.json();
        drawRadar(d);
        drawScope(d);
      } catch (_) {}
    }

    async function pollStatus() {
      try {
        const r = await fetch('/status');
        const d = await r.json();
        const z = d.target_depth_m !== null
          ? `${d.target_depth_m.toFixed(2)} m (RANSAC)`
          : (d.lidar_front_m !== null ? `${d.lidar_front_m.toFixed(2)} m` : 'n/a');
        const tStr = d.cpu_temp_c !== null ? ` | CPU: ${d.cpu_temp_c.toFixed(1)}°C` : '';
        document.getElementById('telemetry').textContent =
          `FPS: ${d.fps.toFixed(1)} | AI: ${d.ai_p50_ms.toFixed(1)} ms | Z: ${z} (${d.lidar_pts_s} pts/s)${tStr}`;
        document.getElementById('mcuStatus').textContent =
          d.mcu_connected ? `MCU: P${d.pan_deg.toFixed(1)}° T${d.tilt_deg.toFixed(1)}°` : 'MCU: disconnected';
        const aiEl = document.getElementById('aiBadge');
        aiEl.textContent = `${d.detector_name} | conf=${d.mean_conf.toFixed(2)}` + (d.drift_alert ? ' | DRIFT!' : '');
        aiEl.className = 'badge mono ' + (d.drift_alert ? 'warn' : 'ok');
        const tempEl = document.getElementById('tempBadge');
        if (d.cpu_temp_c !== null) {
          tempEl.textContent = `CPU: ${d.cpu_temp_c.toFixed(1)}°C` + (d.cpu_temp_c >= 75 ? ' HOT!' : '');
          tempEl.className = 'badge mono ' + (d.cpu_temp_c >= 75 ? 'warn' : (d.cpu_temp_c >= 65 ? 'mid' : 'ok'));
        } else {
          tempEl.textContent = 'CPU: n/a';
          tempEl.className = 'badge mono';
        }
        syncTrackUi(d.face_track, d.face_locked, d.watchdog_tripped);
        syncDemoUi(d.demo_active);
        if (d.face_track || d.watchdog_tripped || d.demo_active) {
          document.getElementById('panSlider').value = Math.round(d.pan_deg);
          document.getElementById('tiltSlider').value = Math.round(d.tilt_deg);
          document.getElementById('panVal').textContent = Math.round(d.pan_deg) + '°';
          document.getElementById('tiltVal').textContent = Math.round(d.tilt_deg) + '°';
        }
      } catch (_) {}
    }
    setInterval(pollStatus, 350);
    setInterval(pollTelemetry, 100);
    pollStatus();
    pollTelemetry();
  </script>
</body>
</html>
"""

PAN_MIN_DEG = 20.0
PAN_MAX_DEG = 160.0
TILT_MIN_DEG = 40.0
TILT_MAX_DEG = 140.0

DEFAULT_PAN_SIGN = -1.0
DEFAULT_TILT_SIGN = 1.0

LIVE_PID_KP = 175.0
LIVE_PID_KI = 0.0
LIVE_PID_KD = 10.0
LIVE_KALMAN_Q = 4000.0

YUNET_INT8_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar_int8.onnx"
)
YUNET_FP32_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar.onnx"
)


def read_cpu_temp_c() -> float | None:
    """Read Raspberry Pi 5 SoC die temperature in Celsius from Linux sysfs."""
    thermal = Path("/sys/class/thermal/thermal_zone0/temp")
    try:
        return round(int(thermal.read_text(encoding="ascii").strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None


def apply_v4l2_controls(device: str, focus_absolute: int) -> None:
    """Lock C922 autofocus and dynamic framerate off using two separate ioctls."""
    if shutil.which("v4l2-ctl") is None:
        return
    for ctrl in (
        "focus_automatic_continuous=0,exposure_dynamic_framerate=0",
        f"focus_absolute={focus_absolute}",
    ):
        res = subprocess.run(
            ["v4l2-ctl", "-d", device, "-c", ctrl],
            check=False,
            capture_output=True,
            text=True,
        )
        if res.returncode != 0 and res.stderr.strip():
            print(f"[v4l2] {ctrl} -> {res.stderr.strip()}", file=sys.stderr)


def resolve_camera_device(requested: str) -> str:
    """Auto-detect USB webcam capture node even if /dev/video0 re-enumerates to /dev/video1."""
    if requested != "auto":
        return requested
    by_id = Path("/dev/v4l/by-id")
    if by_id.exists():
        for pattern in ("*C922*video-index0*", "*Logitech*video-index0*", "*video-index0*"):
            matches = sorted(by_id.glob(pattern))
            if matches:
                return str(matches[0].resolve())
    for dev in ("/dev/video0", "/dev/video1", "/dev/video2"):
        if Path(dev).exists():
            return dev
    return "/dev/video0"


def resolve_mcu_port(requested: str) -> str | None:
    """Auto-detect ESP32-S3 / Arduino serial device across ttyACM0/ttyACM1 re-enumerations."""
    if requested != "auto":
        return requested if Path(requested).exists() else None
    by_id = Path("/dev/serial/by-id")
    if by_id.exists():
        for candidate in sorted(by_id.glob("*1a86*")):
            return str(candidate)
    for dev in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2"):
        if Path(dev).exists():
            return dev
    return None


class PreviewState:
    def __init__(self, device: str, focus: int, save_dir: Path) -> None:
        self.device = device
        self.focus = focus
        self.save_dir = save_dir
        self.lock = threading.Lock()
        self.mcu_lock = threading.Lock()
        self.mcu_ser = None
        self._tlm_buf = bytearray()
        self._cmd_seq: int = 0
        self._t0 = time.monotonic()

        self.pan_deg: float = 90.0
        self.tilt_deg: float = 90.0
        self.watchdog_tripped: bool = False
        self.watchdog_test_until: float = 0.0
        self.demo_active: bool = False
        self._demo_cancel = threading.Event()
        self._demo_thread: threading.Thread | None = None

        self.face_track: bool = False
        self.face_locked: bool = False
        self.use_kalman: bool = True
        self.ctrl_mode: str = "pid"
        self.flip_pan: bool = False
        self.flip_tilt: bool = False

        self.pid_kp: float = LIVE_PID_KP
        self.pid_ki: float = LIVE_PID_KI
        self.pid_kd: float = LIVE_PID_KD
        self.kalman_q: float = LIVE_KALMAN_Q
        self.kf_vx_deg_s: float = 0.0

        self.detector_name: str = "init..."
        self.ai_p50_ms: float = 0.0
        self.mean_conf: float = 0.0
        self.drift_alert: bool = False

        self.raw_frame = None
        self.jpeg_bytes: bytes = b""
        self.fps: float = 0.0
        self.capture_count: int = 0

        self.lidar_front_m: float | None = None
        self.target_depth_m: float | None = None
        self.ransac_inliers: int = 0
        self.ransac_total: int = 0
        self.cone_deg: float = 0.0
        self.lidar_pts_s: int = 0
        self.lidar_samples: list[LidarSample] = []
        self.radar_pts: list[tuple[float, float, int]] = []
        # (t_rel_s, raw_pan_err_deg | None, kf_pan_err_deg | None, pan_deg)
        self.trace: deque[tuple[float, float | None, float | None, float]] = deque(maxlen=140)
        self.stream_clients: int = 0
        self.last_api_poll: float = 0.0
        self.stop_event = threading.Event()

    def connect_mcu(self, port: str, baudrate: int = 115200) -> None:
        try:
            import serial  # type: ignore[import-untyped]

            ser = serial.Serial(port, baudrate=baudrate, timeout=0.05)
            time.sleep(0.3)
            ser.reset_input_buffer()
            ser.write(f"GAINS,{self.pid_kp:.1f},{self.pid_ki:.1f},{self.pid_kd:.1f}\n".encode("ascii"))
            time.sleep(0.08)
            ser.reset_input_buffer()
            with self.mcu_lock:
                self.mcu_ser = ser
            print(
                f"[mcu] Connected to ESP32-S3 on {port} ({baudrate} baud, "
                f"PID Kp={self.pid_kp} Ki={self.pid_ki} Kd={self.pid_kd})"
            )
        except (ImportError, OSError, RuntimeError) as exc:
            print(f"[mcu] Disabled ({exc})", file=sys.stderr)

    def _drain_telemetry_locked(self) -> None:
        if self.mcu_ser is None:
            return
        waiting = getattr(self.mcu_ser, "in_waiting", 0)
        if waiting > 0:
            chunk = self.mcu_ser.read(waiting)
            if chunk:
                self._tlm_buf.extend(chunk)
                if len(self._tlm_buf) > 2048:
                    del self._tlm_buf[:-512]
                frames = decode_tlm_stream(self._tlm_buf)
                if frames:
                    latest = frames[-1]
                    with self.lock:
                        self.pan_deg = latest.pan_deg
                        self.tilt_deg = latest.tilt_deg
                        self.watchdog_tripped = latest.watchdog_tripped

    def drain_mcu_telemetry(self) -> None:
        with self.mcu_lock:
            with contextlib.suppress(OSError):
                self._drain_telemetry_locked()

    def update_live_gains(self, kp: float, ki: float, kd: float, q: float) -> tuple[float, float, float, float]:
        kp = max(0.0, min(400.0, kp))
        ki = max(0.0, min(80.0, ki))
        kd = max(0.0, min(40.0, kd))
        q = max(10.0, min(100000.0, q))
        with self.lock:
            self.pid_kp = kp
            self.pid_ki = ki
            self.pid_kd = kd
            self.kalman_q = q
        with self.mcu_lock:
            if self.mcu_ser is not None:
                with contextlib.suppress(OSError):
                    self.mcu_ser.write(f"GAINS,{kp:.1f},{ki:.1f},{kd:.1f}\n".encode("ascii"))
        return kp, ki, kd, q

    def send_closed_loop(self, pan_err_rad: float, tilt_err_rad: float, mode: int) -> bool:
        """Send an 18-byte Packed Binary CRC-8 command and read back live MCU telemetry."""
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False
            try:
                self._cmd_seq += 1
                pkt = encode_cmd_binary(self._cmd_seq, pan_err_rad, tilt_err_rad, mode)
                self.mcu_ser.write(pkt)
                self._drain_telemetry_locked()
                return True
            except OSError:
                return False

    def send_servo(self, pan_deg: float, tilt_deg: float) -> tuple[bool, float, float]:
        pan = max(PAN_MIN_DEG, min(PAN_MAX_DEG, pan_deg))
        tilt = max(TILT_MIN_DEG, min(TILT_MAX_DEG, tilt_deg))
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False, pan, tilt
            try:
                self.mcu_ser.write(f"P{pan:.1f},T{tilt:.1f}\n".encode("ascii"))
                self._tlm_buf.clear()
                self.mcu_ser.reset_input_buffer()
            except OSError:
                return False, pan, tilt
        with self.lock:
            self.pan_deg = pan
            self.tilt_deg = tilt
            self.watchdog_tripped = False
        return True, pan, tilt

    def hold_manual_position(self) -> None:
        with self.lock:
            pan, tilt = self.pan_deg, self.tilt_deg
        self.send_servo(pan, tilt)

    def home_servos(self) -> bool:
        with self.mcu_lock:
            if self.mcu_ser is None:
                return False
            try:
                self.mcu_ser.write(b"HOME\n")
                self._tlm_buf.clear()
                self.mcu_ser.reset_input_buffer()
            except OSError:
                return False
        with self.lock:
            self.pan_deg = 90.0
            self.tilt_deg = 90.0
            self.watchdog_tripped = False
            self.watchdog_test_until = 0.0
        return True

    def stop_demo_sweep(self) -> None:
        self._demo_cancel.set()
        with self.lock:
            self.demo_active = False

    def start_demo_sweep(self) -> bool:
        """Run a 10-second 50 Hz cosine-eased sentry scan + figure-8 showcase for GIF capture."""
        with self.lock:
            if self.demo_active:
                self._demo_cancel.set()
                self.demo_active = False
                return False
            self.face_track = False
            self.face_locked = False
            self.watchdog_test_until = 0.0
            self.demo_active = True
            p0, t0 = self.pan_deg, self.tilt_deg
        self._demo_cancel.clear()

        def _ramp(u: float, edge: float = 0.15) -> float:
            if u < edge:
                return 0.5 - 0.5 * math.cos(math.pi * (u / edge))
            if u > 1.0 - edge:
                return 0.5 - 0.5 * math.cos(math.pi * ((1.0 - u) / edge))
            return 1.0

        def _worker() -> None:
            t_start = time.monotonic()
            total_s = 10.0
            try:
                while not self.stop_event.is_set() and not self._demo_cancel.is_set():
                    elapsed = time.monotonic() - t_start
                    if elapsed >= total_s:
                        self.send_servo(90.0, 90.0)
                        break
                    if elapsed < 1.0:
                        # Phase 1 (1s): smooth cosine ease to HOME (90, 90)
                        s = 0.5 - 0.5 * math.cos(math.pi * elapsed)
                        pan = p0 + (90.0 - p0) * s
                        tilt = t0 + (90.0 - t0) * s
                    elif elapsed < 5.0:
                        # Phase 2 (4s): wide smooth horizontal sentry scan + subtle nod
                        u = (elapsed - 1.0) / 4.0
                        env = _ramp(u)
                        pan = 90.0 + 40.0 * math.sin(2.0 * math.pi * u) * env
                        tilt = 90.0 - 8.0 * math.sin(2.0 * math.pi * u) * env
                    elif elapsed < 9.5:
                        # Phase 3 (4.5s): fluid 2-axis figure-8 (Lissajous)
                        u = (elapsed - 5.0) / 4.5
                        env = _ramp(u)
                        pan = 90.0 + 34.0 * math.sin(2.0 * math.pi * u) * env
                        tilt = 90.0 + 18.0 * math.sin(4.0 * math.pi * u) * env
                    else:
                        pan, tilt = 90.0, 90.0
                    self.send_servo(pan, tilt)
                    time.sleep(0.02)  # 50 Hz matches exact MG90S servo PWM period
            finally:
                with self.lock:
                    self.demo_active = False

        self._demo_thread = threading.Thread(target=_worker, daemon=True)
        self._demo_thread.start()
        return True

    def close_mcu(self) -> None:
        self.stop_demo_sweep()
        with self.mcu_lock:
            if self.mcu_ser is not None:
                with contextlib.suppress(OSError):
                    self.mcu_ser.write(b"HOME\n")
                    time.sleep(0.05)
                try:
                    self.mcu_ser.close()
                finally:
                    self.mcu_ser = None


def _ensure_model(path: Path, url: str, label: str) -> Path | None:
    if path.exists():
        return path
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        print(f"[face] Downloading {label} -> {path}")
        urllib.request.urlretrieve(url, str(path))  # noqa: S310
        return path
    except OSError as exc:
        print(f"[face] Download failed for {label} ({exc})", file=sys.stderr)
        return None


def build_face_detector(
    model_dir: Path,
) -> tuple[str, Callable[[object], list[tuple[int, int, int, int, float]]] | None]:
    """Build the fastest available face detector: ORT INT8 (51 FPS) -> OpenCV YuNet FP32."""
    import cv2  # type: ignore[import-not-found]
    import numpy as np

    try:
        import onnxruntime as ort  # type: ignore[import-not-found]

        int8_path = _ensure_model(
            model_dir / "face_detection_yunet_2023mar_int8.onnx",
            YUNET_INT8_URL,
            "YuNet INT8 ONNX (98 KB)",
        )
        if int8_path is not None:
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 2
            opts.inter_op_num_threads = 1
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            sess = ort.InferenceSession(
                str(int8_path), sess_options=opts, providers=["CPUExecutionProvider"]
            )
            in_name = sess.get_inputs()[0].name
            canvas = np.zeros((640, 640, 3), dtype=np.uint8)

            def _detect_ort_int8(frame_bgr: object) -> list[tuple[int, int, int, int, float]]:
                h, w = frame_bgr.shape[:2]  # type: ignore[attr-defined]
                if w == 640 and h <= 640:
                    canvas[:h, :w] = frame_bgr
                    canvas[h:, :] = 0
                    sx, sy = 1.0, 1.0
                    inp = canvas
                else:
                    inp = cv2.resize(frame_bgr, (640, 640))
                    sx, sy = w / 640.0, h / 640.0
                tensor = np.ascontiguousarray(inp.transpose(2, 0, 1)[None, :, :, :], dtype=np.float32)
                outs = sess.run(None, {in_name: tensor})
                raw_dets = decode_yunet_ort(outs, input_w=640, input_h=640, score_thresh=0.55)
                return [
                    (round(x * sx), round(y * sy), round(bw * sx), round(bh * sy), sc)
                    for x, y, bw, bh, sc in raw_dets
                ]

            print("[face] Using ONNX Runtime INT8 YuNet (EXP-003 winner, 51 FPS on Pi 5)")
            return "ORT-INT8", _detect_ort_int8
    except (ImportError, RuntimeError, OSError) as exc:
        print(f"[face] ONNX Runtime INT8 unavailable ({exc}); falling back to OpenCV", file=sys.stderr)

    if hasattr(cv2, "FaceDetectorYN"):
        fp32_path = _ensure_model(
            model_dir / "face_detection_yunet_2023mar.onnx",
            YUNET_FP32_URL,
            "YuNet FP32 ONNX (227 KB)",
        )
        if fp32_path is not None:
            yunet = cv2.FaceDetectorYN.create(str(fp32_path), "", (320, 240), 0.55, 0.3, 5000)

            def _detect_cv_fp32(frame_bgr: object) -> list[tuple[int, int, int, int, float]]:
                h, w = frame_bgr.shape[:2]  # type: ignore[attr-defined]
                small = cv2.resize(frame_bgr, (320, 240))
                yunet.setInputSize((320, 240))
                _, faces = yunet.detect(small)
                if faces is None:
                    return []
                sx, sy = w / 320.0, h / 240.0
                return [
                    (
                        round(float(r[0]) * sx),
                        round(float(r[1]) * sy),
                        round(float(r[2]) * sx),
                        round(float(r[3]) * sy),
                        float(r[14]),
                    )
                    for r in faces
                ]

            print("[face] Using OpenCV YuNet FP32 face detector")
            return "OpenCV-FP32", _detect_cv_fp32

    print("[face] No face detector available", file=sys.stderr)
    return "None", None


def camera_worker(state: PreviewState, width: int, height: int, fps: int) -> None:
    import cv2  # type: ignore[import-not-found]

    cap = cv2.VideoCapture(state.device, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap = cv2.VideoCapture(state.device)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    apply_v4l2_controls(state.device, state.focus)

    if not cap.isOpened():
        raise RuntimeError(f"Failed to open camera device: {state.device}")

    cam = CameraIntrinsics.from_json(REPO_ROOT / "config" / "camera_c922.json")
    det_name, detect_faces = build_face_detector(REPO_ROOT / "data" / "raw" / "models")
    with state.lock:
        state.detector_name = det_name

    monitor = RuntimeMonitor(window_size=60, min_confidence_threshold=0.45)
    kf = KalmanFilter2D(process_noise_q=LIVE_KALMAN_Q, meas_noise_r=1.0)

    frame_times: list[float] = []
    controls_reapplied = False
    last_ts = time.monotonic()
    last_face_seen = 0.0
    last_bbox: tuple[int, int, int, int, float] | None = None
    was_tracking = False
    frame_idx = 0
    det_stride = 2  # 15 Hz AI + 30 Hz Kalman prediction + 100 Hz ESP32-S3 PID
    last_temp_check = 0.0
    last_radar_update = 0.0
    ransac_live = None
    radar_pts: list[tuple[float, float, int]] = []

    try:
        while not state.stop_event.is_set():
            # Idle fast-path: nobody tracking or watching -> grab() keeps the V4L2 queue
            # fresh but skips MJPEG decode, overlay and JPEG encode (zero cost to tracking).
            with state.lock:
                viewers = state.stream_clients
                ui_active = (time.monotonic() - state.last_api_poll) < 3.0
                busy = state.face_track or time.monotonic() < state.watchdog_test_until
            if not (busy or was_tracking or viewers > 0 or ui_active):
                if not cap.grab():
                    time.sleep(0.02)
                continue

            ok, frame = cap.read()
            if not ok:
                time.sleep(0.02)
                continue
            if not controls_reapplied:
                with state.lock:
                    init_focus = state.focus
                apply_v4l2_controls(state.device, init_focus)
                controls_reapplied = True

            now = time.monotonic()
            dt = max(1e-3, min(0.15, now - last_ts))
            last_ts = now
            frame_idx += 1

            # Closed-loop thermal load governor (protects PLA enclosure & avoids 85C throttle)
            if now - last_temp_check >= 1.5:
                last_temp_check = now
                t_c = read_cpu_temp_c()
                if t_c is not None:
                    if t_c >= 67.0:
                        det_stride = 3  # 10 Hz AI + 30 Hz Kalman + 100 Hz PID
                    elif t_c <= 62.0:
                        det_stride = 2  # 15 Hz AI + 30 Hz Kalman + 100 Hz PID

            frame_times.append(now)
            frame_times = [t for t in frame_times if now - t <= 1.0]
            cur_fps = float(len(frame_times))

            will_stream = viewers > 0 and frame_idx % 2 == 0
            overlay = frame.copy() if will_stream else frame
            h, w = frame.shape[:2]
            _, _, cx, cy = cam.scaled(w, h)

            with state.lock:
                track_on = state.face_track
                use_kalman = state.use_kalman
                ctrl_mode_str = state.ctrl_mode
                flip_pan = state.flip_pan
                flip_tilt = state.flip_tilt
                cur_pan = state.pan_deg
                cur_tilt = state.tilt_deg
                wd_test_active = now < state.watchdog_test_until
                live_q = state.kalman_q

            kf.set_process_noise(live_q)
            pan_sign = -DEFAULT_PAN_SIGN if flip_pan else DEFAULT_PAN_SIGN
            tilt_sign = -DEFAULT_TILT_SIGN if flip_tilt else DEFAULT_TILT_SIGN
            mcu_mode = MODE_PID if ctrl_mode_str == "pid" else MODE_BANG_BANG

            trace_raw_err: float | None = None
            trace_kf_err: float | None = None
            cone_deg = (90.0 - cur_pan) % 360.0

            if wd_test_active:
                was_tracking = False
                kf.reset()
                last_bbox = None
                state.drain_mcu_telemetry()
                cv2.putText(
                    overlay,
                    "WATCHDOG TEST: HEARTBEAT DROPPED -> ESP32-S3 HOMING",
                    (10, h - 18),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 80, 255),
                    2,
                    cv2.LINE_AA,
                )
            elif track_on and detect_faces is not None:
                was_tracking = True
                run_det = (frame_idx % det_stride == 0) or (not kf.initialized)
                faces: list[tuple[int, int, int, int, float]] = []
                if run_det:
                    t_det0 = time.perf_counter()
                    faces = detect_faces(frame)
                    det_ms = (time.perf_counter() - t_det0) * 1000.0
                    if faces:
                        best = max(faces, key=lambda r: r[2] * r[3])
                        last_bbox = best
                        last_face_seen = now
                        monitor.record(det_ms, best[4])
                    else:
                        monitor.record(det_ms, 0.0)

                    snap = monitor.snapshot()
                    with state.lock:
                        state.ai_p50_ms = snap.p50_ms
                        state.mean_conf = snap.mean_confidence
                        state.drift_alert = snap.drift_alert

                if kf.initialized:
                    kf.predict(dt)

                age_s = now - last_face_seen
                fresh_det = bool(run_det and faces and last_bbox is not None)
                bridged = (not run_det) and (last_bbox is not None) and (age_s < 0.20) and kf.initialized
                coasting = (not fresh_det) and (not bridged) and (last_bbox is not None) and (age_s < 0.40) and kf.initialized

                if fresh_det and last_bbox is not None:
                    bx, by, bw, bh, conf = last_bbox
                    u_raw = bx + 0.5 * bw
                    v_raw = by + 0.45 * bh
                    raw_pan_err_rad, raw_tilt_err_rad = cam.pixel_to_bearing_rad(u_raw, v_raw, w, h)
                    raw_pan_err_deg = math.degrees(raw_pan_err_rad)
                    raw_tilt_err_deg = math.degrees(raw_tilt_err_rad)

                    world_pan_meas = cur_pan + pan_sign * raw_pan_err_deg
                    world_tilt_meas = cur_tilt + tilt_sign * raw_tilt_err_deg
                    kf_pan_deg, kf_tilt_deg = kf.update(world_pan_meas, world_tilt_meas)

                    kf_pan_err_deg = pan_sign * (kf_pan_deg - cur_pan)
                    kf_tilt_err_deg = tilt_sign * (kf_tilt_deg - cur_tilt)
                    trace_raw_err = raw_pan_err_deg
                    trace_kf_err = kf_pan_err_deg

                    cmd_pan_err_deg = kf_pan_err_deg if use_kalman else raw_pan_err_deg
                    cmd_tilt_err_deg = kf_tilt_err_deg if use_kalman else raw_tilt_err_deg

                    if will_stream:
                        cv2.rectangle(overlay, (bx, by), (bx + bw, by + bh), (0, 220, 255), 2)
                elif bridged or coasting:
                    kf_pan_deg, kf_tilt_deg = float(kf.x[0]), float(kf.x[1])
                    cmd_pan_err_deg = pan_sign * (kf_pan_deg - cur_pan)
                    cmd_tilt_err_deg = tilt_sign * (kf_tilt_deg - cur_tilt)
                    trace_kf_err = cmd_pan_err_deg
                    conf = last_bbox[4] if (bridged and last_bbox is not None) else 0.0
                    if will_stream and bridged and last_bbox is not None:
                        bx, by, bw, bh, _ = last_bbox
                        cv2.rectangle(overlay, (bx, by), (bx + bw, by + bh), (0, 220, 255), 2)
                else:
                    kf.reset()
                    cmd_pan_err_deg = 0.0
                    cmd_tilt_err_deg = 0.0
                    conf = 0.0

                locked = bool(fresh_det or bridged or coasting)
                with state.lock:
                    state.face_locked = locked

                if locked:
                    cone_deg = (90.0 - cur_pan + cmd_pan_err_deg) % 360.0
                    if will_stream:
                        u_kf, v_kf = cam.bearing_rad_to_pixel(
                            math.radians(cmd_pan_err_deg), math.radians(cmd_tilt_err_deg), w, h
                        )
                        pt_kf = (round(max(0, min(w - 1, u_kf))), round(max(0, min(h - 1, v_kf))))
                        cv2.circle(overlay, pt_kf, 9, (60, 255, 100), 2, cv2.LINE_AA)
                        cv2.line(overlay, (round(cx), round(cy)), pt_kf, (60, 255, 100), 1, cv2.LINE_AA)

                        vx_deg, vy_deg = kf.velocity_deg_s
                        if use_kalman and (abs(vx_deg) > 1.5 or abs(vy_deg) > 1.5):
                            u_vel = pt_kf[0] + round(pan_sign * vx_deg * 1.4)
                            v_vel = pt_kf[1] + round(tilt_sign * vy_deg * 1.4)
                            cv2.arrowedLine(
                                overlay,
                                pt_kf,
                                (max(0, min(w - 1, u_vel)), max(0, min(h - 1, v_vel))),
                                (60, 255, 100),
                                2,
                                tipLength=0.3,
                            )

                        tag = "COASTING (KF)" if coasting else f"FACE {conf:.2f}"
                        if ransac_live is not None:
                            tag += f" | Z={ransac_live.depth_m:.2f}m ({ransac_live.inliers}/{ransac_live.total})"
                        tag_x = max(6, min(w - 220, pt_kf[0] - 50))
                        tag_y = max(44, pt_kf[1] - 16)
                        cv2.putText(
                            overlay, tag, (tag_x, tag_y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 230, 80), 2, cv2.LINE_AA
                        )

                    send_pan_rad = 0.0 if abs(cmd_pan_err_deg) < 0.7 else math.radians(cmd_pan_err_deg)
                    send_tilt_rad = 0.0 if abs(cmd_tilt_err_deg) < 0.7 else math.radians(cmd_tilt_err_deg)
                    if flip_pan:
                        send_pan_rad = -send_pan_rad
                    if flip_tilt:
                        send_tilt_rad = -send_tilt_rad
                    state.send_closed_loop(send_pan_rad, send_tilt_rad, mcu_mode)
                else:
                    state.send_closed_loop(0.0, 0.0, mcu_mode)
            else:
                if was_tracking:
                    was_tracking = False
                    kf.reset()
                    last_bbox = None
                    with state.lock:
                        state.face_locked = False
                    state.hold_manual_position()

            # Update RANSAC + 2D radar at 10 Hz (matches RPLIDAR scan rate & browser poll)
            if now - last_radar_update >= 0.10:
                last_radar_update = now
                with state.lock:
                    lidar_samples = list(state.lidar_samples)
                ransac_live = ransac_sector_depth_m(lidar_samples, center_deg=cone_deg, half_width_deg=8.0)
                radar_pts = classify_lidar_radar_points(
                    lidar_samples, center_deg=cone_deg, ransac=ransac_live, half_width_deg=8.0
                )
            vx_now, _ = kf.velocity_deg_s
            with state.lock:
                cur_pan_latest = state.pan_deg
                cur_tilt_latest = state.tilt_deg
                wd_flag = state.watchdog_tripped
                p50_ms = state.ai_p50_ms
                state.cone_deg = cone_deg
                state.target_depth_m = ransac_live.depth_m if ransac_live is not None else None
                state.ransac_inliers = ransac_live.inliers if ransac_live is not None else 0
                state.ransac_total = ransac_live.total if ransac_live is not None else 0
                state.radar_pts = radar_pts
                state.kf_vx_deg_s = vx_now if kf.initialized else 0.0
                state.trace.append((round(now - state._t0, 3), trace_raw_err, trace_kf_err, cur_pan_latest))

            # Encode browser MJPEG at 15 FPS (every 2nd frame) only while someone is watching
            if will_stream:
                cv2.drawMarker(
                    overlay,
                    (round(cx), round(cy)),
                    (0, 255, 0),
                    markerType=cv2.MARKER_CROSS,
                    markerSize=22,
                    thickness=1,
                )
                z_txt = f"{ransac_live.depth_m:.2f}m" if ransac_live is not None else "n/a"
                mode_txt = (
                    f"{ctrl_mode_str.upper()}+{'KF' if use_kalman else 'RAW'}"
                    if track_on
                    else "MANUAL"
                )
                ai_hz = round(30 / det_stride)
                hud = (
                    f"{cur_fps:.0f}fps | {det_name}@{ai_hz}Hz {p50_ms:.1f}ms | "
                    f"{mode_txt} | P{cur_pan_latest:.0f} T{cur_tilt_latest:.0f} | Z={z_txt}"
                )
                cv2.putText(
                    overlay, hud, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 255, 0), 1, cv2.LINE_AA
                )
                if wd_flag:
                    cv2.putText(
                        overlay,
                        "WATCHDOG TRIPPED - SAFE HOMING",
                        (10, 48),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.58,
                        (0, 80, 255),
                        2,
                        cv2.LINE_AA,
                    )

                encoded_ok, buf = cv2.imencode(".jpg", overlay, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
                if encoded_ok:
                    with state.lock:
                        state.raw_frame = frame
                        state.jpeg_bytes = buf.tobytes()
                        state.fps = cur_fps
            else:
                with state.lock:
                    state.fps = cur_fps
    finally:
        cap.release()


def _resolve_lidar_port(preferred: str) -> str | None:
    if Path(preferred).exists():
        return preferred
    by_id = Path("/dev/serial/by-id")
    if by_id.exists():
        for cand in sorted(by_id.glob("*CP210*")):
            return str(cand)
    for dev in ("/dev/ttyUSB0", "/dev/ttyUSB1"):
        if Path(dev).exists():
            return dev
    return None


def lidar_worker(state: PreviewState, port: str) -> None:
    while not state.stop_event.is_set():
        dev = _resolve_lidar_port(port)
        if dev is None:
            time.sleep(1.5)
            continue
        reader = RplidarReader(dev)
        try:
            reader.open()
        except ImportError as exc:
            print(f"[lidar] Disabled ({exc})", file=sys.stderr)
            return
        except (OSError, RuntimeError) as exc:
            print(f"[lidar] Open failed on {dev} ({exc}); retrying in 1.5s...", file=sys.stderr)
            time.sleep(1.5)
            continue

        print(f"[lidar] Streaming RPLIDAR A1 on {dev}")
        window_start = time.monotonic()
        pts = 0
        try:
            while not state.stop_event.is_set():
                batch = reader.read_samples()
                if not batch:
                    continue
                pts += len(batch)
                now = time.monotonic()
                if now - window_start >= 0.2:
                    recent = reader.recent_samples()
                    front = sector_median_distance_m(recent, center_deg=0.0)
                    with state.lock:
                        state.lidar_samples = recent
                        state.lidar_front_m = front
                        state.lidar_pts_s = int(pts / (now - window_start))
                    pts = 0
                    window_start = now
        except (OSError, RuntimeError) as exc:
            print(f"[lidar] USB hiccup on {dev} ({exc}); reconnecting...", file=sys.stderr)
            with state.lock:
                state.lidar_pts_s = 0
        finally:
            reader.close()
        time.sleep(1.5)


def make_handler(state: PreviewState) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: object) -> None:
            return

        def _send_json(self, payload: dict[str, object]) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/":
                body = HTML_PAGE.replace("__FOCUS__", str(state.focus)).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == "/status":
                with state.lock:
                    state.last_api_poll = time.monotonic()
                    payload: dict[str, object] = {
                        "fps": state.fps,
                        "focus": state.focus,
                        "captures": state.capture_count,
                        "lidar_front_m": state.lidar_front_m,
                        "target_depth_m": state.target_depth_m,
                        "lidar_pts_s": state.lidar_pts_s,
                        "mcu_connected": state.mcu_ser is not None,
                        "pan_deg": state.pan_deg,
                        "tilt_deg": state.tilt_deg,
                        "face_track": state.face_track,
                        "face_locked": state.face_locked,
                        "demo_active": state.demo_active,
                        "watchdog_tripped": state.watchdog_tripped,
                        "detector_name": state.detector_name,
                        "ai_p50_ms": state.ai_p50_ms,
                        "mean_conf": state.mean_conf,
                        "drift_alert": state.drift_alert,
                        "cpu_temp_c": read_cpu_temp_c(),
                    }
                self._send_json(payload)
                return

            if parsed.path == "/telemetry":
                with state.lock:
                    payload = {
                        "cone_deg": state.cone_deg,
                        "ransac_depth_m": state.target_depth_m,
                        "ransac_inliers": state.ransac_inliers,
                        "ransac_total": state.ransac_total,
                        "radar": state.radar_pts,
                        "trace": list(state.trace),
                        "kf_vx_deg_s": state.kf_vx_deg_s,
                        "pan_deg": state.pan_deg,
                    }
                self._send_json(payload)
                return

            if parsed.path == "/stream.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                with state.lock:
                    state.stream_clients += 1
                try:
                    while not state.stop_event.is_set():
                        with state.lock:
                            jpg = state.jpeg_bytes
                        if not jpg:
                            time.sleep(0.03)
                            continue
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode("ascii")
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                        time.sleep(0.033)
                except (BrokenPipeError, ConnectionResetError):
                    return
                finally:
                    with state.lock:
                        state.stream_clients = max(0, state.stream_clients - 1)
                return

            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/capture":
                import cv2  # type: ignore[import-not-found]

                with state.lock:
                    frame = None if state.raw_frame is None else state.raw_frame.copy()
                if frame is None:
                    self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, "No frame yet")
                    return
                state.save_dir.mkdir(parents=True, exist_ok=True)
                with state.lock:
                    state.capture_count += 1
                    idx = state.capture_count
                fname = f"calib_{idx:03d}_focus{state.focus}.png"
                cv2.imwrite(str(state.save_dir / fname), frame)
                self._send_json({"count": idx, "file": fname})
                return

            if parsed.path == "/focus":
                qs = parse_qs(parsed.query)
                val = max(0, min(250, int(qs.get("val", [str(state.focus)])[0])))
                apply_v4l2_controls(state.device, val)
                with state.lock:
                    state.focus = val
                self._send_json({"focus": val})
                return

            if parsed.path == "/gains":
                qs = parse_qs(parsed.query)
                kp = float(qs.get("kp", [str(state.pid_kp)])[0])
                ki = float(qs.get("ki", [str(state.pid_ki)])[0])
                kd = float(qs.get("kd", [str(state.pid_kd)])[0])
                q = float(qs.get("q", [str(state.kalman_q)])[0])
                kp, ki, kd, q = state.update_live_gains(kp, ki, kd, q)
                self._send_json({"kp": kp, "ki": ki, "kd": kd, "q": q})
                return

            if parsed.path == "/servo":
                qs = parse_qs(parsed.query)
                pan_req = float(qs.get("pan", [str(state.pan_deg)])[0])
                tilt_req = float(qs.get("tilt", [str(state.tilt_deg)])[0])
                state.stop_demo_sweep()
                with state.lock:
                    state.watchdog_test_until = 0.0
                ok, pan, tilt = state.send_servo(pan_req, tilt_req)
                self._send_json({"connected": ok, "pan": pan, "tilt": tilt})
                return

            if parsed.path == "/home":
                state.stop_demo_sweep()
                with state.lock:
                    state.face_track = False
                    state.face_locked = False
                    state.watchdog_test_until = 0.0
                ok = state.home_servos()
                self._send_json({"connected": ok, "pan": 90.0, "tilt": 90.0})
                return

            if parsed.path == "/demo_sweep":
                active = state.start_demo_sweep()
                self._send_json({"demo_active": active})
                return

            if parsed.path == "/track":
                qs = parse_qs(parsed.query)
                en = qs.get("enable", ["0"])[0] == "1"
                if en:
                    state.stop_demo_sweep()
                fp = qs.get("flip_pan", ["0"])[0] == "1"
                ft = qs.get("flip_tilt", ["0"])[0] == "1"
                kf = qs.get("kalman", ["1"])[0] == "1"
                mode = qs.get("mode", ["pid"])[0]
                if mode not in ("pid", "bangbang"):
                    mode = "pid"
                with state.lock:
                    state.face_track = en
                    state.flip_pan = fp
                    state.flip_tilt = ft
                    state.use_kalman = kf
                    state.ctrl_mode = mode
                    state.watchdog_test_until = 0.0
                    if not en:
                        state.face_locked = False
                    locked = state.face_locked
                    wd = state.watchdog_tripped
                self._send_json({"face_track": en, "face_locked": locked, "watchdog_tripped": wd})
                return

            if parsed.path == "/watchdog_test":
                state.stop_demo_sweep()
                state.send_closed_loop(0.0, 0.0, MODE_PID)
                with state.lock:
                    state.face_track = False
                    state.face_locked = False
                    state.watchdog_test_until = time.monotonic() + 2.5
                self._send_json({"message": "Heartbeat dropped — watching 500ms watchdog..."})
                return

            self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="Sentinel Turret Engineering Ground Station HUD")
    parser.add_argument(
        "--device",
        default="auto",
        help="V4L2 camera device ('auto' checks /dev/v4l/by-id and /dev/video0..2)",
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--focus", type=int, default=0, help="Locked C922 focus_absolute (0-250)")
    parser.add_argument("--lidar-port", default="/dev/ttyUSB0", help="RPLIDAR A1 serial device")
    parser.add_argument("--no-lidar", action="store_true", help="Disable RPLIDAR A1 reader")
    parser.add_argument(
        "--mcu-port",
        default="auto",
        help="ESP32-S3 / Uno serial device ('auto' checks /dev/serial/by-id and /dev/ttyACM*)",
    )
    parser.add_argument("--no-mcu", action="store_true", help="Disable MCU servo control")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--save-dir",
        type=Path,
        default=REPO_ROOT / "data" / "raw" / "calibration",
        help="Directory for raw chessboard PNG captures",
    )
    args = parser.parse_args()

    cam_dev = resolve_camera_device(args.device)
    print(f"[cam] Using V4L2 camera device: {cam_dev}")
    state = PreviewState(device=cam_dev, focus=args.focus, save_dir=args.save_dir)
    if not args.no_mcu:
        mcu_port = resolve_mcu_port(args.mcu_port)
        if mcu_port is not None:
            state.connect_mcu(mcu_port)
        else:
            print("[mcu] No MCU serial device found", file=sys.stderr)

    cam_t = threading.Thread(
        target=camera_worker, args=(state, args.width, args.height, args.fps), daemon=True
    )
    cam_t.start()

    lidar_t: threading.Thread | None = None
    if not args.no_lidar and Path(args.lidar_port).exists():
        lidar_t = threading.Thread(target=lidar_worker, args=(state, args.lidar_port), daemon=True)
        lidar_t.start()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    print(f"Live Engineering HUD ready -> http://192.168.1.138:{args.port}/  (Ctrl+C to stop)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping preview...")
    finally:
        state.stop_event.set()
        server.server_close()
        cam_t.join(timeout=2.0)
        if lidar_t is not None:
            lidar_t.join(timeout=2.0)
        state.close_mcu()


if __name__ == "__main__":
    main()
