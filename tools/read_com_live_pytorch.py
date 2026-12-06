import contextlib as _pidbot_ctx
import sys as _pidbot_sys
import time as _pidbot_time
import types as _pidbot_types

if "prompt_toolkit" not in _pidbot_sys.modules:
    try:
        import prompt_toolkit  # noqa: F401
    except ImportError:
        _pt = _pidbot_types.ModuleType("prompt_toolkit")
        _pt_patch = _pidbot_types.ModuleType("prompt_toolkit.patch_stdout")


        class _StubPromptSession:
            def __init__(self, *args, **kwargs):
                pass

            def prompt(self, *args, **kwargs):
                while True:
                    _pidbot_time.sleep(3600)


        @_pidbot_ctx.contextmanager
        def _stub_patch_stdout(*args, **kwargs):
            yield


        _pt.PromptSession = _StubPromptSession
        _pt_patch.patch_stdout = _stub_patch_stdout
        _pidbot_sys.modules["prompt_toolkit"] = _pt
        _pidbot_sys.modules["prompt_toolkit.patch_stdout"] = _pt_patch

if "serial" not in _pidbot_sys.modules:
    try:
        import serial  # noqa: F401
    except ImportError:
        _ser = _pidbot_types.ModuleType("serial")
        _ser_tools = _pidbot_types.ModuleType("serial.tools")
        _ser_list = _pidbot_types.ModuleType("serial.tools.list_ports")


        class _SerialException(Exception):
            pass


        class _StubSerial:
            def __init__(self, *args, **kwargs):
                raise _SerialException("pyserial not installed; use --sim or install pyserial")


        _ser.Serial = _StubSerial
        _ser.SerialException = _SerialException
        _ser_list.comports = lambda *a, **kw: []
        _ser.tools = _ser_tools
        _ser_tools.list_ports = _ser_list
        _pidbot_sys.modules["serial"] = _ser
        _pidbot_sys.modules["serial.tools"] = _ser_tools
        _pidbot_sys.modules["serial.tools.list_ports"] = _ser_list

# !/usr/bin/env python3
import argparse
import json
import math
import random
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import os
import serial
import struct
from prompt_toolkit import PromptSession
from prompt_toolkit.patch_stdout import patch_stdout

try:
    import torch
    import torch.nn as nn
    import torch.optim as optim
    HAS_TORCH = True
except ImportError:
    HAS_TORCH = False

# PIDBOT_HEADLESS_SHIM_APPLIED
import contextlib as _pidbot_ctx2
import sys as _pidbot_sys2
import time as _pidbot_time2

if not _pidbot_sys2.stdin.isatty():
    class _HeadlessPromptSession:
        def __init__(self, *args, **kwargs):
            pass

        def prompt(self, *args, **kwargs):
            while True:
                _pidbot_time2.sleep(3600)


    @_pidbot_ctx2.contextmanager
    def _headless_patch_stdout(*args, **kwargs):
        yield


    PromptSession = _HeadlessPromptSession
    patch_stdout = _headless_patch_stdout

# ==============================================================================
# ГЛОБАЛЬНЫЙ ПОТОКОБЕЗОПАСНЫЙ БУФЕР ДАННЫХ И ССЫЛКА НА WORKER
# ==============================================================================
# Расчёт количества точек по времени окна:
# F_CPU (16 MHz) / (510 тактов Phase Correct PWM * 256 тиков маски 0xFF) ≈ 122.55 Гц
# F_CPU = 16 MHz, период Phase Correct PWM = 510 тактов (0xFF * 2),
# делитель по маске (freqCounter & 0xFF) == 0 -> срабатывает каждые (0xFF + 1) тиков

F_CPU = 16_000_000  # Частота кварца ATmega328P (16 МГц)
PWM_PERIOD_TICKS = 0xFF * 2  # 510 тактов (Phase Correct PWM, 8-bit)
FREQ_MASK = 0x3FF  # Маска из прошивки: if ((freqCounter & 0xFF) == 0)

SAMPLE_RATE_HZ = F_CPU / (PWM_PERIOD_TICKS * (FREQ_MASK + 1))
WINDOW_SECONDS = 10.0
MAX_POINTS = int(round(SAMPLE_RATE_HZ * WINDOW_SECONDS))

data_lock = threading.Lock()
telemetry_buffer = deque(maxlen=MAX_POINTS)
ACTIVE_WORKER = None
NEURO_TUNER = None

if HAS_TORCH:
    class PIDTunerNet(nn.Module):
        def __init__(self, window_size: int = 15):
            super().__init__()
            input_dim = window_size * 3 + 6
            self.net = nn.Sequential(
                nn.Linear(input_dim, 64),
                nn.LayerNorm(64),
                nn.Tanh(),
                nn.Linear(64, 32),
                nn.Tanh(),
                nn.Linear(32, 6),
                nn.Tanh()
            )

        def forward(self, state):
            return self.net(state)


class OnlinePIDAutoTuner:
    def __init__(
        self,
        telemetry_buf,
        lock,
        get_worker_fn,
        logger,
        is_sim: bool = False,
        base_pid=(0.21, 0.0001, 5.0, 0.014, -2.45, 0.994),
        max_delta_ratio=(0.15, 0.25, 0.15, 0.25, 0.35, 0.003),
        update_interval: float = 0.50,
        window_size: int = 15,
        weights_path: str = "pid_tuner.pt"
    ):
        self.buffer = telemetry_buf
        self.lock = lock
        self.get_worker = get_worker_fn
        self.logger = logger
        self.is_sim = is_sim
        self.weights_path = weights_path

        if len(base_pid) == 3:
            base_pid = (*base_pid, 0.014, -2.45, 0.994)
        self.base_kp, self.base_ki, self.base_kd, self.base_kv, self.base_off, self.base_gyro = base_pid
        self.cur_kp, self.cur_ki, self.cur_kd, self.cur_kv, self.cur_off, self.cur_gyro = base_pid
        self.max_delta = max_delta_ratio

        self.update_interval = update_interval
        self.window_size = window_size
        self.enabled = False
        self.running = True
        self.last_cost = 0.0

        if HAS_TORCH:
            self.device = torch.device("cpu")
            self.model = PIDTunerNet(window_size=window_size).to(self.device)
            if os.path.exists(self.weights_path):
                try:
                    self.model.load_state_dict(torch.load(self.weights_path, map_location=self.device))
                    print(f"[NEURO-PID] Загружены сохраненные веса из {self.weights_path}")
                except Exception as e:
                    print(f"[NEURO-PID] Не удалось загрузить веса: {e}")
            self.optimizer = optim.Adam(self.model.parameters(), lr=3e-3)
        else:
            self.model = None

        self.prev_state = None
        self.prev_log_prob = None
        self.prev_loss_metric = None
        self.exploration_std = 0.06

    def toggle(self, state=None):
        if not HAS_TORCH:
            print("[NEURO-PID] Ошибка: установите torch и numpy (pip install torch numpy)")
            return
        self.enabled = (not self.enabled) if state is None else bool(state)
        if not self.enabled:
            self.prev_state = None
            self.prev_loss_metric = None
        msg = f"AI Auto-Tune: {'ВКЛ' if self.enabled else 'ВЫКЛ'}"
        print(f"[NEURO-PID] {msg}")
        self.logger.log("AI", msg)

    def save_weights(self):
        if HAS_TORCH and self.model is not None:
            torch.save(self.model.state_dict(), self.weights_path)
            msg = f"Веса нейросети сохранены в {self.weights_path}"
            print(f"[NEURO-PID] {msg}")
            self.logger.log("AI", msg)

    def update_single_param(self, prefix: str, val: float):
        if prefix == "p":
            self.base_kp = self.cur_kp = val
        elif prefix == "i":
            self.base_ki = self.cur_ki = val
        elif prefix == "k":
            self.base_kd = self.cur_kd = val
        elif prefix == "v":
            self.base_kv = self.cur_kv = val
        elif prefix == "o":
            self.base_off = self.cur_off = val
        elif prefix == "g":
            self.base_gyro = self.cur_gyro = val
        self.prev_state = None
        self.prev_loss_metric = None

    def get_status(self):
        return {
            "enabled": self.enabled,
            "available": HAS_TORCH,
            "kp": round(self.cur_kp, 4),
            "ki": round(self.cur_ki, 6),
            "kd": round(self.cur_kd, 4),
            "kv": round(self.cur_kv, 4),
            "off": round(self.cur_off, 2),
            "gyro": round(self.cur_gyro, 4),
            "cost": round(self.last_cost, 4),
        }

    def _build_state(self, points):
        recent = points[-self.window_size:]
        feats = []
        for p in recent:
            feats.extend([
                p["ang"] / 45.0,
                p["gyr"] / 200.0,
                p["pid"] / 100.0
            ])
        feats.extend([
            (self.cur_kp - self.base_kp) / (self.base_kp + 1e-6),
            (self.cur_ki - self.base_ki) / (self.base_ki + 1e-6),
            (self.cur_kd - self.base_kd) / (self.base_kd + 1e-6),
            (self.cur_kv - self.base_kv) / (self.base_kv + 1e-6),
            (self.cur_off - self.base_off) / 5.0,
            (self.cur_gyro - self.base_gyro) / 0.02,
        ])
        return torch.tensor(feats, dtype=torch.float32, device=self.device)

    def _compute_cost(self, points):
        recent = points[-self.window_size:]
        n = len(recent)
        angle_cost = sum((pt["ang"] / 10.0) ** 2 for pt in recent) / n
        wobble_cost = sum((pt["gyr"] / 50.0) ** 2 for pt in recent) / n
        if n > 1:
            diffs = [(recent[i]["pid"] - recent[i - 1]["pid"]) ** 2 for i in range(1, n)]
            jerk_cost = (sum(diffs) / len(diffs)) / 100.0
        else:
            jerk_cost = 0.0
        return float(1.5 * angle_cost + 0.8 * wobble_cost + 0.5 * jerk_cost)

    def _send_pid_to_worker(self, kp: float, ki: float, kd: float, kv: float = 0.02, off: float = -1.0, gyro: float = 0.991):
        worker = self.get_worker()
        if not worker:
            return
        if self.is_sim:
            worker.handle_command(f"kp{kp:.4f}", silent=True)
            worker.handle_command(f"ki{ki:.6f}", silent=True)
            worker.handle_command(f"kd{kd:.4f}", silent=True)
            worker.handle_command(f"o{off:.2f}", silent=True)
        else:
            for cmd_str in (f"p{kp:.4f}", f"i{ki:.6f}", f"k{kd:.4f}", f"v{kv:.4f}", f"o{off:.2f}"):
                worker.send_command(cmd_str)
                time.sleep(0.025)

    def step(self):
        with self.lock:
            if len(self.buffer) < self.window_size:
                return
            points = list(self.buffer)[-self.window_size:]

        # При падении ставим обучение на паузу, не сбрасывая текущие коэффициенты
        if abs(points[-1]["ang"]) > 40.0:
            self.prev_state = None
            self.prev_loss_metric = None
            return

        current_cost = self._compute_cost(points)
        self.last_cost = current_cost
        state = self._build_state(points)

        if self.prev_state is not None and self.prev_loss_metric is not None:
            advantage = max(-2.0, min(2.0, self.prev_loss_metric - current_cost))
            loss = -self.prev_log_prob * advantage
            self.optimizer.zero_grad()
            loss.backward()
            self.optimizer.step()

        mean_action = self.model(state)
        dist = torch.distributions.Normal(mean_action, self.exploration_std)
        action = dist.sample()
        action_clamped = torch.clamp(action, -1.0, 1.0)

        self.prev_state = state
        self.prev_log_prob = dist.log_prob(action).sum()
        self.prev_loss_metric = current_cost

        deltas = action_clamped.detach().tolist()
        self.cur_kp = max(0.0, self.base_kp * (1.0 + deltas[0] * self.max_delta[0]))
        self.cur_ki = max(0.0, self.base_ki * (1.0 + deltas[1] * self.max_delta[1]))
        self.cur_kd = max(0.0, self.base_kd * (1.0 + deltas[2] * self.max_delta[2]))
        self.cur_kv = max(0.0, self.base_kv * (1.0 + deltas[3] * self.max_delta[3]))
        # Offset и Gyro_amt меняются аддитивно (в градусах и долях фильтра)
        self.cur_off = max(-15.0, min(15.0, self.base_off + deltas[4] * self.max_delta[4]))
        self.cur_gyro = max(0.90, min(0.999, self.base_gyro + deltas[5] * self.max_delta[5]))

        self._send_pid_to_worker(self.cur_kp, self.cur_ki, self.cur_kd, self.cur_kv, self.cur_off, self.cur_gyro)

    def run(self):
        while self.running:
            if self.enabled and HAS_TORCH:
                try:
                    self.step()
                except Exception as e:
                    print(f"[NEURO-PID] Ошибка шага: {e}")
            time.sleep(self.update_interval)

# ==============================================================================
# HTML5 + VANILLA JS ВЕБ-ОСЦИЛЛОГРАФ + ПУЛЬТ УПРАВЛЕНИЯ WASD
# ==============================================================================
HTML_PAGE = r"""<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="UTF-8">
<title>Robotics Telemetry Oscilloscope &amp; Control</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background-color: #1e1e1e;
    color: #e0e0e0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, monospace;
    display: flex;
    flex-direction: column;
    height: 100vh;
    overflow: hidden;
    user-select: none;
  }
  header {
    background-color: #252526;
    padding: 12px 20px;
    border-bottom: 1px solid #333;
    display: flex;
    justify-content: space-between;
    align-items: center;
    flex-wrap: wrap;
    gap: 15px;
  }
  .title { font-weight: bold; font-size: 16px; color: #fff; }
  .legend { display: flex; gap: 20px; font-size: 14px; flex-wrap: wrap; }
  .legend-item { display: flex; align-items: center; gap: 6px; }
  .dot { width: 12px; height: 12px; border-radius: 50%; display: inline-block; }
  .val { font-weight: bold; min-width: 70px; display: inline-block; text-align: right; }
  #canvas-container {
    flex: 1;
    min-height: 0; /* Важно для flexbox, чтобы график не выдавливался за экран */
    position: relative;
    width: 100%;
    overflow: hidden;
  }
  canvas {
    display: block;
    width: 100%;
    height: 100%;
  }

  /* Панель настройки PID в левом нижнем углу */
  #pid-overlay {
    z-index: 9999;
    position: absolute;
    bottom: 25px;
    left: 65px;
    background: rgba(37, 37, 38, 0.88);
    border: 1px solid #444;
    border-radius: 10px;
    padding: 12px 14px;
    display: flex;
    flex-direction: column;
    gap: 8px;
    backdrop-filter: blur(4px);
  }
  .pid-row {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    font-size: 13px;
  }
  .pid-row label {
    min-width: 68px;
    color: #ccc;
    font-weight: bold;
  }
  .pid-row input {
    width: 85px;
    background: #1e1e1e;
    border: 1px solid #555;
    border-radius: 4px;
    color: #fff;
    padding: 4px 6px;
    font-family: monospace;
    font-size: 13px;
    text-align: right;
  }
  .pid-row input:focus {
    outline: none;
    border-color: #2196f3;
  }
  .btn-set {
    background: #2e7d32;
    border: 1px solid #4caf50;
    border-radius: 4px;
    color: #fff;
    padding: 4px 10px;
    font-size: 12px;
    font-weight: bold;
    cursor: pointer;
    transition: background 0.1s;
  }
  .btn-set:hover { background: #388e3c; }
  .btn-set:active { background: #1b5e20; }
  .pid-row input.ai-managed { border-color: #00bcd4; color: #4dd0e1; }
  .ai-divider { border-top: 1px solid #444; margin-top: 4px; padding-top: 8px; display: flex; flex-direction: column; gap: 6px; }
  .ai-controls { display: flex; gap: 6px; }
  .btn-ai { flex: 1; background: #333337; border: 1px solid #666; border-radius: 5px; color: #ddd; padding: 6px 8px; font-size: 12px; font-weight: bold; cursor: pointer; }
  .btn-ai.active { background: #006064; border-color: #00bcd4; color: #e0f7fa; }
  .btn-save { background: #37474f; border: 1px solid #607d8b; border-radius: 5px; color: #eceff1; padding: 6px 8px; font-size: 12px; cursor: pointer; }
  .ai-status { font-size: 11px; color: #9e9e9e; display: flex; justify-content: space-between; }

  /* Панель управления движением в правом нижнем углу */
  #controls-overlay {
    position: absolute;
    bottom: 25px;
    right: 30px;
    background: rgba(37, 37, 38, 0.88);
    border: 1px solid #444;
    border-radius: 10px;
    padding: 12px;
    display: flex;
    flex-direction: column;
    align-items: center;
    gap: 6px;
    backdrop-filter: blur(4px);
  }
  .ctrl-title { font-size: 11px; color: #aaa; margin-bottom: 4px; }
  .ctrl-row { display: flex; gap: 6px; }
  .btn {
    width: 44px;
    height: 44px;
    background: #333337;
    border: 1px solid #555;
    border-radius: 6px;
    color: #fff;
    font-weight: bold;
    font-size: 14px;
    cursor: pointer;
    display: flex;
    align-items: center;
    justify-content: center;
    transition: background 0.1s;
  }
  .btn:hover { background: #45454a; }
  .btn.active { background: #2196f3; border-color: #64b5f6; color: #fff; }
  .btn-stop { width: 144px; height: 32px; font-size: 12px; background: #4a2525; border-color: #7a3b3b; }
  .btn-stop:hover { background: #633030; }
</style>
</head>
<body>
<header>
  <div class="title">PID &amp; IMU Real-Time Scope</div>
  <div class="legend">
    <div class="legend-item">
      <span class="dot" style="background:#ff9800;"></span>
      <span>Acc_angle:</span>
      <span id="val-acc" class="val" style="color:#ff9800;">0.00°</span>
    </div>
    <div class="legend-item">
      <span class="dot" style="background:#2196f3;"></span>
      <span>robot_angle:</span>
      <span id="val-ang" class="val" style="color:#2196f3;">0.00°</span>
    </div>
    <div class="legend-item">
      <span class="dot" style="background:#4caf50;"></span>
      <span>Cycle / Gyro:</span>
      <span id="val-gyr" class="val" style="color:#4caf50;">0.00</span>
    </div>
    <div class="legend-item">
      <span class="dot" style="background:#ba68c8;"></span>
      <span>MotorPower:</span>
      <span id="val-pid" class="val" style="color:#ba68c8;">0.00 %</span>
    </div>
  </div>
</header>
<div id="canvas-container">
  <canvas id="scope"></canvas>

  <!-- Панель настройки коэффициентов PID -->
  <div id="pid-overlay">
    <div class="ctrl-title">Настройка PID (Enter / Set)</div>
    <div class="pid-row">
      <label for="inp-kp">Kp:</label>
      <input type="number" id="inp-kp" step="0.01" value="__INIT_KP__" onkeydown="handlePidKey(event, 'p', 'inp-kp')">
      <button class="btn-set" onclick="sendPid('p', 'inp-kp')">Set</button>
    </div>
    <div class="pid-row">
      <label for="inp-ki">Ki (Kc):</label>
      <input type="number" id="inp-ki" step="0.0001" value="__INIT_KI__" onkeydown="handlePidKey(event, 'i', 'inp-ki')">
      <button class="btn-set" onclick="sendPid('i', 'inp-ki')">Set</button>
    </div>
    <div class="pid-row">
      <label for="inp-kd">Kd:</label>
      <input type="number" id="inp-kd" step="0.1" value="__INIT_KD__" onkeydown="handlePidKey(event, 'k', 'inp-kd')">
      <button class="btn-set" onclick="sendPid('k', 'inp-kd')">Set</button>
    </div>
    <div class="pid-row">
      <label for="inp-kv">Kv:</label>
      <input type="number" id="inp-kv" step="0.005" value="0.020" onkeydown="handlePidKey(event, 'v', 'inp-kv')">
      <button class="btn-set" onclick="sendPid('v', 'inp-kv')">Set</button>
    </div>
    <div class="pid-row">
      <label for="inp-off">Offset:</label>
      <input type="number" id="inp-off" step="0.1" value="-1.0" onkeydown="handlePidKey(event, 'o', 'inp-off')">
      <button class="btn-set" onclick="sendPid('o', 'inp-off')">Set</button>
    </div>
    <div class="pid-row">
      <label for="inp-gyro">Gyro_amt:</label>
      <input type="number" id="inp-gyro" step="0.001" min="0" max="1" value="0.991" onkeydown="handlePidKey(event, 'g', 'inp-gyro')">
      <button class="btn-set" onclick="sendPid('g', 'inp-gyro')">Set</button>
    </div>
    <div class="ai-divider">
      <div class="ai-controls">
        <button class="btn-ai" id="btn-ai-toggle" onclick="sendOnce('ai_toggle')">AI Auto-Tune: OFF</button>
        <button class="btn-save" onclick="sendOnce('ai_save'); this.textContent='Saved!'; setTimeout(()=>this.textContent='Save .pt', 1500);">Save .pt</button>
      </div>
      <div class="ai-status">
        <span id="ai-state-text">Ручной режим</span>
        <span id="ai-cost-text">Cost: 0.000</span>
      </div>
    </div>
  </div>

  <!-- Панель управления движением -->
  <div id="controls-overlay">
    <div class="ctrl-title">Движение: WASD / Стрелки</div>
    <div class="ctrl-row">
      <button class="btn" id="btn-w" onmousedown="startCmd('w')" onmouseup="stopCmd()" onmouseleave="stopCmd()">W</button>
    </div>
    <div class="ctrl-row">
      <button class="btn" id="btn-a" onmousedown="startCmd('a')" onmouseup="stopCmd()" onmouseleave="stopCmd()">A</button>
      <button class="btn" id="btn-s" onmousedown="startCmd('s')" onmouseup="stopCmd()" onmouseleave="stopCmd()">S</button>
      <button class="btn" id="btn-d" onmousedown="startCmd('d')" onmouseup="stopCmd()" onmouseleave="stopCmd()">D</button>
    </div>
    <div class="ctrl-row">
      <button class="btn btn-stop" onclick="sendOnce('0')">STOP (0 / Space)</button>
    </div>
  </div>
</div>

<script>
const canvas = document.getElementById('scope');
const ctx = canvas.getContext('2d');
const MAX_POINTS = __MAX_POINTS__;
const WINDOW_SEC = __WINDOW_SEC__;
const Y_MIN = -120;
const Y_MAX = 120;

let points = [];

function resizeCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.parentElement.getBoundingClientRect();
  canvas.width = rect.width * dpr;
  canvas.height = rect.height * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}
window.addEventListener('resize', resizeCanvas);
resizeCanvas();

function mapY(val, height, padTop, padBottom) {
  const clamped = Math.max(Y_MIN, Math.min(Y_MAX, val));
  const usableHeight = height - padTop - padBottom;
  return padTop + usableHeight * (1 - (clamped - Y_MIN) / (Y_MAX - Y_MIN));
}

function drawGrid(width, height, padLeft, padRight, padTop, padBottom) {
  ctx.clearRect(0, 0, width, height);
  ctx.font = '12px monospace';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';

  for (let deg = Y_MIN; deg <= Y_MAX; deg += 30) {
    const y = mapY(deg, height, padTop, padBottom);
    ctx.beginPath();
    ctx.moveTo(padLeft, y);
    ctx.lineTo(width - padRight, y);

    if (deg === 0) {
      ctx.strokeStyle = '#757575';
      ctx.lineWidth = 1.5;
    } else {
      ctx.strokeStyle = '#2d2d30';
      ctx.lineWidth = 1;
    }
    ctx.stroke();

    ctx.fillStyle = deg === 0 ? '#ffffff' : '#9e9e9e';
    ctx.fillText((deg > 0 ? '+' : '') + deg, padLeft - 10, y);
  }

  const usableWidth = width - padLeft - padRight;
  ctx.strokeStyle = '#2d2d30';
  ctx.lineWidth = 1;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';
  const gridCols = 10; // деления каждые 10 секунд для окна 60с
  for (let i = 0; i <= gridCols; i++) {
    const x = padLeft + (usableWidth / gridCols) * i;
    ctx.beginPath();
    ctx.moveTo(x, padTop);
    ctx.lineTo(x, height - padBottom);
    ctx.stroke();

    ctx.fillStyle = '#9e9e9e';
    const secAgo = ((10 - i) * (WINDOW_SEC / 10)).toFixed(1).replace(/\.0$/, '');
    ctx.fillText(i === 10 ? '0s' : `-${secAgo}s`, x, height - padBottom + 4);
  }

}


function drawSeries(key, color, width, height, padLeft, padRight, padTop, padBottom) {
  if (points.length < 2) return;
  const usableWidth = width - padLeft - padRight;
  const stepX = usableWidth / (MAX_POINTS - 1);
  const startIdx = MAX_POINTS - points.length;

  ctx.beginPath();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';

  for (let i = 0; i < points.length; i++) {
    const x = padLeft + (startIdx + i) * stepX;
    const y = mapY(points[i][key], height, padTop, padBottom);
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
  ctx.stroke();
}
function render() {
  const rect = canvas.parentElement.getBoundingClientRect();
  const width = rect.width;
  const height = rect.height;
  const padLeft = 55;
  const padRight = 28;
  const padTop = 20;
  const padBottom = 28;

  drawGrid(width, height, padLeft, padRight, padTop, padBottom);

  drawSeries('acc', '#ff9800', width, height, padLeft, padRight, padTop, padBottom);
  drawSeries('ang', '#2196f3', width, height, padLeft, padRight, padTop, padBottom);
  drawSeries('gyr', '#4caf50', width, height, padLeft, padRight, padTop, padBottom);
  drawSeries('pid', '#ba68c8', width, height, padLeft, padRight, padTop, padBottom);

  if (points.length > 0) {
    const last = points[points.length - 1];
    document.getElementById('val-acc').textContent = last.acc.toFixed(2) + '°';
    document.getElementById('val-ang').textContent = last.ang.toFixed(2) + '°';
    document.getElementById('val-gyr').textContent = last.gyr.toFixed(2);
    document.getElementById('val-pid').textContent = last.pid.toFixed(2) + ' %';
  }
}

function updateAIUI(ai) {
  if (!ai) return;
  const btn = document.getElementById('btn-ai-toggle');
  const stateTxt = document.getElementById('ai-state-text');
  const costTxt = document.getElementById('ai-cost-text');
  const fields = [
    [document.getElementById('inp-kp'), ai.kp],
    [document.getElementById('inp-ki'), ai.ki],
    [document.getElementById('inp-kd'), ai.kd],
    [document.getElementById('inp-kv'), ai.kv],
    [document.getElementById('inp-off'), ai.off],
    [document.getElementById('inp-gyro'), ai.gyro]
  ];
  if (!ai.available) {
    btn.textContent = 'PyTorch не найден';
    btn.disabled = true;
    stateTxt.textContent = 'pip install torch';
    return;
  }
  if (ai.enabled) {
    btn.textContent = 'AI Auto-Tune: ON';
    btn.classList.add('active');
    stateTxt.textContent = 'Подбор 6 параметров...';
    fields.forEach(([el, val]) => {
      if (!el) return;
      el.classList.add('ai-managed');
      if (document.activeElement !== el && val !== undefined) el.value = val;
    });
  } else {
    btn.textContent = 'AI Auto-Tune: OFF';
    btn.classList.remove('active');
    stateTxt.textContent = 'Ручной режим';
    fields.forEach(([el]) => { if (el) el.classList.remove('ai-managed'); });
  }
  costTxt.textContent = 'Cost: ' + ai.cost.toFixed(3);
}

async function pollData() {
  try {
    const resp = await fetch('/data');
    if (resp.ok) {
      const payload = await resp.json();
      points = payload.points || [];
      updateAIUI(payload.ai);
      render();
    }
  } catch (e) {
  } finally {
    setTimeout(pollData, 100);
  }
}
pollData();

// ============================================================================
// ОТПРАВКА КОЭФФИЦИЕНТОВ PID
// ============================================================================
function sendPid(prefix, inputId) {
  const inp = document.getElementById(inputId);
  const val = parseFloat(inp.value);
  if (!isNaN(val)) {
    sendOnce(prefix + val);
    inp.blur();
  }
}

function handlePidKey(e, prefix, inputId) {
  e.stopPropagation(); // Не запускать WASD при вводе цифр
  if (e.key === 'Enter') {
    e.preventDefault();
    sendPid(prefix, inputId);
  }
}

// ============================================================================
// ЛОГИКА УПРАВЛЕНИЯ ДВИЖЕНИЕМ (WASD / СТРЕЛКИ / МЫШЬ)
// ============================================================================
let activeMoveCmd = null;

function sendOnce(cmd) {
  fetch('/cmd', { method: 'POST', body: cmd }).catch(() => {});
}

function highlightBtn(cmd) {
  ['w', 'a', 's', 'd'].forEach(k => {
    const el = document.getElementById('btn-' + k);
    if (el) el.classList.toggle('active', k === cmd);
  });
}

function startCmd(cmd) {
  if (activeMoveCmd !== cmd) {
    activeMoveCmd = cmd;
    highlightBtn(cmd);
    sendOnce(cmd);
  }
}

function stopCmd() {
  if (activeMoveCmd !== null) {
    activeMoveCmd = null;
    highlightBtn(null);
    sendOnce('x');
  }
}

setInterval(() => {
  if (activeMoveCmd) {
    sendOnce(activeMoveCmd);
  }
}, 90);

const KEY_MAP = {
  'w': 'w', 'ц': 'w', 'arrowup': 'w',
  's': 's', 'ы': 's', 'arrowdown': 's',
  'a': 'a', 'ф': 'a', 'arrowleft': 'a',
  'd': 'd', 'в': 'd', 'arrowright': 'd'
};

window.addEventListener('keydown', (e) => {
  if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
  if (e.repeat) return;
  const k = e.key.toLowerCase();
// В обработчике клавиши пробел (window.addEventListener('keydown', ...)):
  if (k === ' ' || k === '0') {
    e.preventDefault();
    activeMoveCmd = null;
    highlightBtn(null);
    sendOnce('0');
    return;
  }

  if (k === 'x' || k === 'ч') {
    e.preventDefault();
    stopCmd(); // Сбрасывает activeMoveCmd, гасит подсветку и отправляет 'x'
    return;
  }
  if (KEY_MAP[k]) {
    e.preventDefault();
    startCmd(KEY_MAP[k]);
  }
});

window.addEventListener('keyup', (e) => {
  if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
  const k = e.key.toLowerCase();
  if (KEY_MAP[k] && KEY_MAP[k] === activeMoveCmd) {
    stopCmd();
  }
});

window.addEventListener('blur', stopCmd);
</script>
</body>
</html>
"""


# ==============================================================================
# ВЕБ-СЕРВЕР ТЕЛЕМЕТРИИ И ПРИЕМА КОМАНД УПРАВЛЕНИЯ
# ==============================================================================
class TelemetryHTTPHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/" or self.path == "/index.html":
            init_kp = NEURO_TUNER.cur_kp if NEURO_TUNER else 0.20
            init_ki = NEURO_TUNER.cur_ki if NEURO_TUNER else 0.0001
            init_kd = NEURO_TUNER.cur_kd if NEURO_TUNER else 4.1
            html = (
                HTML_PAGE
                .replace("__MAX_POINTS__", str(MAX_POINTS))
                .replace("__WINDOW_SEC__", str(WINDOW_SECONDS))
                .replace("__INIT_KP__", str(init_kp))
                .replace("__INIT_KI__", str(init_ki))
                .replace("__INIT_KD__", str(init_kd))
            )
            content = html.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
        elif self.path == "/data":
            with data_lock:
                pts = list(telemetry_buffer)
            ai_status = NEURO_TUNER.get_status() if NEURO_TUNER else None
            payload = json.dumps({"points": pts, "ai": ai_status}).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path == "/cmd":
            length = int(self.headers.get("Content-Length", 0))
            cmd = self.rfile.read(length).decode("utf-8", errors="ignore").strip()
            if cmd:
                print(f"[WEB CMD] {cmd}")
                if cmd == "ai_toggle" and NEURO_TUNER:
                    NEURO_TUNER.toggle()
                    if not NEURO_TUNER.enabled:
                        NEURO_TUNER.save_weights()
                elif cmd == "ai_save" and NEURO_TUNER:
                    NEURO_TUNER.save_weights()
                else:
                    if NEURO_TUNER and len(cmd) > 1 and cmd[0].lower() in ("p", "i", "k", "v", "o", "g"):
                        try:
                            NEURO_TUNER.update_single_param(cmd[0].lower(), float(cmd[1:]))
                        except ValueError:
                            pass
                    if ACTIVE_WORKER:
                        if hasattr(ACTIVE_WORKER, "send_command"):
                            ACTIVE_WORKER.send_command(cmd)
                        elif hasattr(ACTIVE_WORKER, "handle_command"):
                            ACTIVE_WORKER.handle_command(cmd)
            self.send_response(200)
            self.send_header("Content-Length", "0")
            self.end_headers()
        else:
            self.send_error(404)

    def log_message(self, format, *args):
        pass


def start_web_server(port: int):
    server = ThreadingHTTPServer(("0.0.0.0", port), TelemetryHTTPHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server


# ==============================================================================
# ЛОГИРОВАНИЕ В ФАЙЛ
# ==============================================================================
class DebugLogger:
    def __init__(self, filename: str = "com_debug.log"):
        self.filename = filename
        self.lock = threading.Lock()

    def log(self, direction: str, message: str):
        ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        line = f"[{ts}] [{direction}] {message.strip()}\n"
        with self.lock:
            with open(self.filename, "a", encoding="utf-8") as f:
                f.write(line)


# ==============================================================================
# ФИЗИЧЕСКИЙ СИМУЛЯТОР ОБРАТНОГО МАЯТНИКА (--sim)
# ==============================================================================
class PendulumSimulator:
    def __init__(self, logger: DebugLogger):
        self.logger = logger
        self.lock = threading.Lock()
        self.running = True

        self.Kp = 0.85
        self.Ki = 4.50
        self.Kd = 0.035
        self.Gyro_amount = 0.996

        self.dt = 0.004
        self.com_offset = 1.5
        self.MAX_VOLTS = 9.6
        self.INTEGRAL_MAX = 4.0

        self.true_angle = 0.5
        self.angular_vel = 0.0
        self.robot_angle = 0.5
        self.acc_angle = 0.5
        self.gyro_y = 0.0
        self.integral_sum = 0.0
        self.target_voltage = 0.0
        self.vertical = True
        self.external_kick = 0.0
        self.drive_bias = 0.0

    def reset(self):
        with self.lock:
            self.true_angle = 15.0
            self.angular_vel = 0.0
            self.robot_angle = 15.0
            self.integral_sum = 0.0
            self.target_voltage = 0.0
            self.vertical = False
            self.drive_bias = 0.0
        msg = "SIM: Сброс маятника в наклон 15.0°"
        print(msg)
        self.logger.log("SIM", msg)

    def kick(self):
        with self.lock:
            self.external_kick = random.choice([-1.0, 1.0]) * 180.0
        msg = "SIM: Приложен внешний импульс толчка!"
        print(msg)
        self.logger.log("SIM", msg)

    def handle_command(self, cmd: str, silent: bool = False):
        cmd = cmd.strip()
        if not cmd:
            return
        if not silent:
            self.logger.log("TX_SIM", cmd)

        low = cmd.lower()
        if low in ("reset", "0"):
            self.reset()
            return
        if low == "kick":
            self.kick()
            return

        with self.lock:
            if low == "w":
                self.drive_bias = 2.0
                return
            if low == "s":
                self.drive_bias = -2.0
                return
            if low in ("x", "a", "d"):
                self.drive_bias = 0.0
                return

            try:
                if low.startswith("kp"):
                    self.Kp = float(low[2:])
                    if not silent:
                        print(f"SIM: Kp = {self.Kp}")
                elif low.startswith("p"):
                    self.Kp = float(low[1:])
                    if not silent:
                        print(f"SIM: Kp = {self.Kp}")
                elif low.startswith("ki"):
                    self.Ki = float(low[2:])
                    self.integral_sum = 0.0
                    if not silent:
                        print(f"SIM: Ki = {self.Ki}")
                elif low.startswith("i"):
                    self.Ki = float(low[1:])
                    self.integral_sum = 0.0
                    if not silent:
                        print(f"SIM: Ki = {self.Ki}")
                elif low.startswith("kd"):
                    self.Kd = float(low[2:])
                    if not silent:
                        print(f"SIM: Kd = {self.Kd}")
                elif low.startswith("k"):
                    self.Kd = float(low[1:])
                    if not silent:
                        print(f"SIM: Kd = {self.Kd}")
                elif low.startswith("g"):
                    val = float(low[1:])
                    if 0.0 <= val <= 1.0:
                        self.Gyro_amount = val
                        print(f"SIM: Gyro_amount = {self.Gyro_amount}")
                else:
                    print(f"SIM: Неизвестная команда '{cmd}'. Доступны: kp, ki, kd, g, kick, reset, w/a/s/d/x")
            except ValueError:
                print(f"SIM: Ошибка формата числа в команде '{cmd}'")

    def run(self):
        step_counter = 0
        next_step_time = time.perf_counter()

        while self.running:
            next_step_time += self.dt
            with self.lock:
                self.acc_angle = self.true_angle + random.gauss(0.0, 2.5)
                self.gyro_y = self.angular_vel + random.gauss(0.0, 0.4)

                self.robot_angle = (
                        (self.robot_angle + self.gyro_y * self.dt) * self.Gyro_amount
                        + self.acc_angle * (1.0 - self.Gyro_amount)
                )

                abs_ang = abs(self.robot_angle)
                if not self.vertical and abs_ang < 1.0:
                    self.vertical = True
                elif self.vertical and abs_ang > 40.0:
                    self.vertical = False

                if self.vertical:
                    err = self.robot_angle - self.drive_bias
                    p_term = self.Kp * err
                    self.integral_sum += self.Ki * err * self.dt
                    self.integral_sum = max(-self.INTEGRAL_MAX, min(self.INTEGRAL_MAX, self.integral_sum))
                    d_term = -self.Kd * self.gyro_y

                    raw_v = p_term + self.integral_sum + d_term
                    self.target_voltage = max(-self.MAX_VOLTS, min(self.MAX_VOLTS, raw_v))
                else:
                    self.integral_sum = 0.0
                    self.target_voltage = 0.0

                gravity_torque = 38.0 * math.sin(math.radians(self.true_angle + self.com_offset))
                motor_torque = 11.5 * self.target_voltage
                damping = 0.35 * self.angular_vel

                angular_acc = gravity_torque - motor_torque - damping + self.external_kick
                self.external_kick = 0.0

                self.angular_vel += angular_acc * self.dt
                self.true_angle += self.angular_vel * self.dt

                if self.true_angle > 85.0:
                    self.true_angle = 85.0
                    self.angular_vel = 0.0
                elif self.true_angle < -85.0:
                    self.true_angle = -85.0
                    self.angular_vel = 0.0

                step_counter += 1
                if step_counter >= 10:
                    step_counter = 0
                    pwr_pct = (abs(self.target_voltage) / self.MAX_VOLTS) * 100.0
                    point = {
                        "t": time.time(),
                        "ang": round(self.robot_angle, 4),
                        "acc": round(self.acc_angle, 4),
                        "gyr": round(self.gyro_y, 2),
                        "pid": round(pwr_pct, 2),
                    }
                    with data_lock:
                        telemetry_buffer.append(point)

            sleep_time = next_step_time - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                next_step_time = time.perf_counter()


# ==============================================================================
# МЕНЕДЖЕР COM-ПОРТА С АВТОПЕРЕПОДКЛЮЧЕНИЕМ И РАЗБОРОМ STX-ПАКЕТОВ
# ==============================================================================
class SerialWorker:
    def __init__(self, port: str, baudrate: int, logger: DebugLogger):
        self.port = port
        self.baudrate = baudrate
        self.logger = logger
        self.ser = None
        self.ser_lock = threading.Lock()
        self.running = True

    def send_command(self, cmd: str):
        cmd_clean = cmd.strip()
        if not cmd_clean:
            return
        with self.ser_lock:
            if self.ser and self.ser.is_open:
                try:
                    if len(cmd_clean) == 1 and cmd_clean.lower() in ("w", "a", "s", "d", "x", "0"):
                        payload = cmd_clean.encode("utf-8")
                    else:
                        payload = (cmd_clean + "\n").encode("utf-8")
                    self.ser.write(payload)
                    self.logger.log("TX", cmd_clean)
                except serial.SerialException as e:
                    print(f"[SERIAL] Ошибка отправки: {e}")
            else:
                print("[SERIAL] Порт не подключен. Команда не отправлена.")

    def _parse_stx_packet(self, pkt: bytes) -> bool:
        if len(pkt) != 11:
            return False
        hdr1, hdr2, ang_x100, acc_x100, pwr_raw, gyro_raw, crc, footer = struct.unpack("<BBhhBhBB", pkt)
        if hdr1 != 0xAA or hdr2 != 0x55 or footer != 0x03:
            return False
        calc_crc = 0
        for b in bytes(memoryview(pkt))[2:9]:
            calc_crc ^= b
        if calc_crc != crc:
            self.logger.log("ERR_CRC", f"CRC mismatch: exp {calc_crc:#04x}, got {crc:#04x}")
            return False
        point = {
            "ang": round(ang_x100 / 100.0, 4),
            "acc": round(acc_x100 / 100.0, 4),
            "gyr": round(gyro_raw / 65.536, 2),
            "pid": round(pwr_raw * 0.39215686, 2),
        }
        with data_lock:
            telemetry_buffer.append(point)
        self.logger.log("RX_BIN", f"ang={point.get('ang'):.2f}, acc={point.get('acc'):.2f}, pwr={point.get('pid'):.1f}%, gyro={point.get('gyr'):.2f}°/s")
        return True

    def run(self):
        rx_buf = bytearray()

        while self.running:
            try:
                print(f"[SERIAL] Подключение к {self.port} ({self.baudrate} бод)...")
                ser_conn = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=0.05,
                    dsrdtr=False,
                    rtscts=False,
                )
                with self.ser_lock:
                    self.ser = ser_conn
                print(f"[SERIAL] Успешно подключено к {self.port}")
                self.logger.log("SYS", f"Connected to {self.port} at {self.baudrate}")

                while self.running:
                    chunk = ser_conn.read(ser_conn.in_waiting or 1)
                    if not chunk:
                        continue
                    rx_buf.extend(chunk)

                    while rx_buf:
                        hdr_idx = rx_buf.find(b"\xaa\x55")
                        if hdr_idx == 0:
                            if len(rx_buf) < 11:
                                break
                            pkt = bytes(rx_buf[:11])
                            if self._parse_stx_packet(pkt):
                                del rx_buf[:11]
                            else:
                                rx_buf.pop(0)
                            continue
                        if hdr_idx == -1 and rx_buf[-1] == 0xAA:
                            if len(rx_buf) > 1:
                                line = bytes(rx_buf[:-1]).decode("utf-8", errors="ignore").strip()
                                if line and all(0x20 <= ord(c) <= 0x7E or ord(c) >= 0x400 for c in line):
                                    self.logger.log("RX", line)
                                    print(f"[MCU] {line}")
                                del rx_buf[:-1]
                            break
                        nl_idx = rx_buf.find(b"\n")
                        if hdr_idx != -1 and (nl_idx == -1 or hdr_idx < nl_idx):
                            raw_txt = bytes(rx_buf[:hdr_idx])
                            del rx_buf[:hdr_idx]
                        elif nl_idx != -1:
                            raw_txt = bytes(rx_buf[:nl_idx + 1])
                            del rx_buf[:nl_idx + 1]
                        else:
                            if len(rx_buf) > 256:
                                rx_buf.clear()
                            break
                        line = raw_txt.decode("utf-8", errors="ignore").strip()
                        if line and all(0x20 <= ord(c) <= 0x7E or ord(c) >= 0x400 for c in line):
                            self.logger.log("RX", line)
                            print(f"[MCU] {line}")

            except (serial.SerialException, OSError) as e:
                with self.ser_lock:
                    if self.ser:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None
                rx_buf.clear()
                print(f"[SERIAL] Связь потеряна ({e}). Повтор через 1.5 с...")
                self.logger.log("ERR", f"Serial disconnected: {e}")
                time.sleep(1.5)


# ==============================================================================
# ТОЧКА ВХОДА И ИНТЕРАКТИВНЫЙ ТЕРМИНАЛ
# ==============================================================================
def main():
    global ACTIVE_WORKER, NEURO_TUNER

    parser = argparse.ArgumentParser(
        description="COM-терминал, веб-осциллограф и пульт управления роботом"
    )
    parser.add_argument("-p", "--port", type=str, help="Путь к COM-порту (например, /dev/tty.usbserial-... или COM3)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Скорость порта (по умолчанию 230400)")
    parser.add_argument("-w", "--web-port", type=int, default=8000, help="Порт веб-сервера (по умолчанию 8000)")
    parser.add_argument("--sim", action="store_true", help="Запуск в режиме физической симуляции без платы")
    args = parser.parse_args()

    if not args.sim and not args.port:
        parser.error("Укажите COM-порт через флаг -p /dev/tty... или запустите в режиме симуляции --sim")

    logger = DebugLogger("com_debug.log")
    start_web_server(args.web_port)
    print(f"[WEB] Осциллограф и пульт WASD запущены: http://127.0.0.1:{args.web_port}")

    sim_worker = None
    serial_worker = None

    if args.sim:
        sim_worker = PendulumSimulator(logger)
        ACTIVE_WORKER = sim_worker
        base_pid = (sim_worker.Kp, sim_worker.Ki, sim_worker.Kd)
        t = threading.Thread(target=sim_worker.run, daemon=True)
        t.start()
        print("[SIM] Режим симуляции активен. Управление: WASD в браузере или команды в консоли.")
    else:
        serial_worker = SerialWorker(args.port, args.baud, logger)
        ACTIVE_WORKER = serial_worker
        base_pid = (0.21, 0.0001, 5.0)
        t = threading.Thread(target=serial_worker.run, daemon=True)
        t.start()
        print("[TERM] Подключено. Управление: WASD в браузере, либо команды (например: o8.5) в консоли.")

    NEURO_TUNER = OnlinePIDAutoTuner(
        telemetry_buf=telemetry_buffer,
        lock=data_lock,
        get_worker_fn=lambda: ACTIVE_WORKER,
        logger=logger,
        is_sim=args.sim,
        base_pid=base_pid
    )
    threading.Thread(target=NEURO_TUNER.run, daemon=True).start()

    session = PromptSession()
    with patch_stdout():
        while True:
            try:
                user_input = session.prompt("> ")
                cmd_clean = user_input.strip()
                if cmd_clean.lower() in ("exit", "quit"):
                    break
                if cmd_clean.lower() == "ai":
                    NEURO_TUNER.toggle()
                    continue
                if cmd_clean.lower() == "save":
                    NEURO_TUNER.save_weights()
                    continue
                if len(cmd_clean) > 1 and cmd_clean[0].lower() in ("p", "i", "k", "v", "o", "g"):
                    try:
                        NEURO_TUNER.update_single_param(cmd_clean[0].lower(), float(cmd_clean[1:]))
                    except ValueError:
                        pass
                if args.sim and sim_worker:
                    sim_worker.handle_command(user_input)
                elif serial_worker:
                    serial_worker.send_command(user_input)
            except (KeyboardInterrupt, EOFError):
                break

    print("\nЗавершение работы...")
    NEURO_TUNER.running = False
    if sim_worker:
        sim_worker.running = False
    if serial_worker:
        serial_worker.running = False
        with serial_worker.ser_lock:
            if serial_worker.ser and serial_worker.ser.is_open:
                serial_worker.ser.close()


if __name__ == "__main__":
    main()
