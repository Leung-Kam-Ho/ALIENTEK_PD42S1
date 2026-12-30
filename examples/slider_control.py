"""Example: real-time Web UI angle slider for the ALIENTEK PD42S1.

Starts a lightweight local HTTP server (Python standard library only, no extra
dependencies) with Server-Sent Events (SSE) for live telemetry and an interactive
SVG dial + real-time angle slider in your browser.

Usage:
    uv run python examples/slider_control.py
    uv run python examples/slider_control.py -g 4 -o 27308 --min-deg -90 --max-deg 90
    uv run python examples/slider_control.py --host 0.0.0.0 --http-port 8765
"""

from __future__ import annotations

import argparse
import json
import threading
import time
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

from alientek_pd42s1 import (
    DEFAULT_ADDRESS,
    DEFAULT_BAUDRATE,
    PD42S1,
    PD42S1Error,
    SystemStatus,
    WorkMode,
)

HTML_PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>ALIENTEK PD42S1 — Real-Time Angle Control</title>
<style>
  :root {
    --bg: #0f1117;
    --card: #171a22;
    --border: #262b38;
    --text: #e6e9f2;
    --muted: #8b93a7;
    --cyan: #38bdf8;
    --amber: #f59e0b;
    --green: #22c55e;
    --red: #ef4444;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    display: flex;
    justify-content: center;
    padding: 24px 16px;
  }
  .wrap { width: 100%; max-width: 780px; display: grid; gap: 16px; }
  header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    flex-wrap: wrap;
    gap: 10px;
  }
  h1 { margin: 0; font-size: 1.25rem; font-weight: 600; }
  .sub { color: var(--muted); font-size: 0.85rem; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
  .badge {
    padding: 4px 10px;
    border-radius: 999px;
    font-size: 0.78rem;
    font-weight: 600;
    letter-spacing: 0.03em;
    background: #1f2937;
    color: var(--muted);
  }
  .badge.ok { background: rgba(34, 197, 94, 0.16); color: var(--green); }
  .badge.moving { background: rgba(56, 189, 248, 0.16); color: var(--cyan); }
  .badge.disabled { background: rgba(245, 158, 11, 0.16); color: var(--amber); }
  .badge.err { background: rgba(239, 68, 68, 0.18); color: var(--red); }

  .card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 14px;
    padding: 18px;
  }
  .top-grid {
    display: grid;
    grid-template-columns: 220px 1fr;
    gap: 20px;
    align-items: center;
  }
  @media (max-width: 640px) {
    .top-grid { grid-template-columns: 1fr; justify-items: center; }
  }
  .stats {
    width: 100%;
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 10px;
  }
  .stat {
    background: #12151c;
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 10px 12px;
  }
  .stat .k { font-size: 0.74rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.04em; }
  .stat .v { font-size: 1.05rem; font-weight: 600; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; margin-top: 3px; }
  .stat .v.cyan { color: var(--cyan); }
  .stat .v.amber { color: var(--amber); }

  .slider-head {
    display: flex;
    justify-content: space-between;
    align-items: baseline;
    margin-bottom: 10px;
  }
  .slider-title { font-weight: 600; font-size: 0.95rem; }
  .slider-readout {
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 1.35rem;
    font-weight: 700;
    color: var(--amber);
  }
  input[type="range"] {
    width: 100%;
    accent-color: var(--cyan);
    height: 8px;
    cursor: pointer;
  }
  .ticks {
    display: flex;
    justify-content: space-between;
    color: var(--muted);
    font-size: 0.78rem;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    margin-top: 4px;
  }
  .presets {
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
    margin-top: 14px;
  }
  button {
    background: #202533;
    color: var(--text);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 8px 13px;
    font-size: 0.88rem;
    font-weight: 500;
    cursor: pointer;
    transition: background 0.12s, border-color 0.12s;
  }
  button:hover { background: #2a3142; border-color: #3a4359; }
  button.primary { background: rgba(56, 189, 248, 0.18); border-color: var(--cyan); color: var(--cyan); }
  button.warn { background: rgba(245, 158, 11, 0.16); border-color: var(--amber); color: var(--amber); }
  button.danger { background: rgba(239, 68, 68, 0.16); border-color: var(--red); color: var(--red); }

  .controls-grid {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 16px;
  }
  @media (max-width: 640px) {
    .controls-grid { grid-template-columns: 1fr; }
  }
  .field-head {
    display: flex;
    justify-content: space-between;
    font-size: 0.85rem;
    margin-bottom: 6px;
  }
  .field-val { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; color: var(--cyan); }
  .inline-inputs {
    display: flex;
    gap: 10px;
    align-items: center;
    flex-wrap: wrap;
    margin-top: 12px;
  }
  .inline-inputs label { font-size: 0.83rem; color: var(--muted); display: flex; align-items: center; gap: 6px; }
  .inline-inputs input[type="number"] {
    width: 96px;
    background: #12151c;
    border: 1px solid var(--border);
    color: var(--text);
    border-radius: 6px;
    padding: 5px 8px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  }
  .actions { display: flex; flex-wrap: wrap; gap: 10px; }
  .hint { color: var(--muted); font-size: 0.8rem; margin-top: 10px; }
  #errBanner {
    display: none;
    background: rgba(239, 68, 68, 0.14);
    border: 1px solid var(--red);
    color: #fca5a5;
    padding: 10px 14px;
    border-radius: 10px;
    font-size: 0.86rem;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  }
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div>
      <h1>ALIENTEK PD42S1 Angle Control</h1>
      <div class="sub" id="connInfo">Connecting...</div>
    </div>
    <span class="badge" id="stateBadge">CONNECTING</span>
  </header>

  <div id="errBanner"></div>

  <div class="card top-grid">
    <svg id="dial" viewBox="0 0 220 220" width="210" height="210">
      <circle cx="110" cy="110" r="84" fill="#12151c" stroke="#2f3647" stroke-width="2" />
      <g id="ticks"></g>
      <text x="110" y="18" text-anchor="middle" fill="#8b93a7" font-size="11" font-family="monospace">0°</text>
      <text x="206" y="114" text-anchor="middle" fill="#8b93a7" font-size="10" font-family="monospace">+90</text>
      <text x="14" y="114" text-anchor="middle" fill="#8b93a7" font-size="10" font-family="monospace">-90</text>
      <text x="110" y="212" text-anchor="middle" fill="#8b93a7" font-size="10" font-family="monospace">±180</text>
      <line id="targetNeedle" x1="110" y1="110" x2="110" y2="32" stroke="#f59e0b" stroke-width="2.5" stroke-dasharray="5 4" stroke-linecap="round" />
      <line id="actualNeedle" x1="110" y1="110" x2="110" y2="38" stroke="#38bdf8" stroke-width="4.5" stroke-linecap="round" />
      <circle cx="110" cy="110" r="6" fill="#e6e9f2" />
    </svg>

    <div class="stats">
      <div class="stat"><div class="k">Actual Angle</div><div class="v cyan" id="vActual">--</div></div>
      <div class="stat"><div class="k">Target Angle</div><div class="v amber" id="vTarget">--</div></div>
      <div class="stat"><div class="k">Raw Position</div><div class="v" id="vRaw">--</div></div>
      <div class="stat"><div class="k">Tracking Error</div><div class="v" id="vErr">--</div></div>
      <div class="stat"><div class="k">Motor Speed</div><div class="v" id="vSpeed">--</div></div>
      <div class="stat"><div class="k">Power (V / I)</div><div class="v" id="vPower">--</div></div>
    </div>
  </div>

  <div class="card">
    <div class="slider-head">
      <span class="slider-title">Target Angle</span>
      <span class="slider-readout" id="sliderReadout">0.0°</span>
    </div>
    <input id="angleSlider" type="range" min="-180" max="180" step="0.5" value="0" />
    <div class="ticks" id="sliderTicks"></div>
    <div class="presets" id="presetRow"></div>
    <div class="hint">Shortcuts: ← / → (±1°), Shift + ← / → (±10°), 0 (home to 0°), Space (enable/disable)</div>
  </div>

  <div class="card">
    <div class="controls-grid">
      <div>
        <div class="field-head"><span>Motor Speed</span><span class="field-val" id="rpmVal">300 RPM</span></div>
        <input id="rpmSlider" type="range" min="10" max="1500" step="10" value="300" />
      </div>
      <div>
        <div class="field-head"><span>Acceleration (0–200)</span><span class="field-val" id="accelVal">80</span></div>
        <input id="accelSlider" type="range" min="0" max="200" step="5" value="80" />
      </div>
    </div>

    <div class="inline-inputs">
      <label>Gear Ratio 1:<input id="gearInput" type="number" step="0.1" min="0.1" value="4" /></label>
      <label>Zero Offset:<input id="offsetInput" type="number" step="1" value="27308" /></label>
      <button id="applyCfgBtn">Apply</button>
    </div>
  </div>

  <div class="card">
    <div class="actions">
      <button id="enableBtn" class="primary">Disable Motor</button>
      <button id="zeroHereBtn">Set Zero Here</button>
      <button id="stopBtn" class="warn">Stop</button>
      <button id="clearBtn" class="danger">Clear Fault</button>
    </div>
  </div>
</div>

<script>
const $ = (id) => document.getElementById(id);

// Draw 30-deg dial ticks
(() => {
  const g = $("ticks");
  for (let d = 0; d < 360; d += 30) {
    const rad = (d - 90) * Math.PI / 180;
    const inner = d % 90 === 0 ? 73 : 78;
    const line = document.createElementNS("http://www.w3.org/2000/svg", "line");
    line.setAttribute("x1", 110 + inner * Math.cos(rad));
    line.setAttribute("y1", 110 + inner * Math.sin(rad));
    line.setAttribute("x2", 110 + 84 * Math.cos(rad));
    line.setAttribute("y2", 110 + 84 * Math.sin(rad));
    line.setAttribute("stroke", d % 90 === 0 ? "#64748b" : "#334155");
    line.setAttribute("stroke-width", d % 90 === 0 ? "2" : "1");
    g.appendChild(line);
  }
})();

let cfg = { min_deg: -180, max_deg: 180, enabled: true };
let dragging = false;
let sendTimer = null;
let pendingDeg = null;

function setNeedle(el, deg, len) {
  const rad = (deg - 90) * Math.PI / 180;
  el.setAttribute("x2", (110 + len * Math.cos(rad)).toFixed(1));
  el.setAttribute("y2", (110 + len * Math.sin(rad)).toFixed(1));
}

async function postJSON(url, body) {
  try {
    await fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
  } catch (_) {}
}

function flushTarget() {
  sendTimer = null;
  if (pendingDeg === null) return;
  const deg = pendingDeg;
  pendingDeg = null;
  postJSON("/api/target", {
    deg,
    rpm: Number($("rpmSlider").value),
    accel: Number($("accelSlider").value),
  });
}

function sendTarget(deg, immediate = false) {
  const clamped = Math.max(cfg.min_deg, Math.min(cfg.max_deg, deg));
  $("angleSlider").value = clamped;
  $("sliderReadout").textContent = `${clamped >= 0 ? "+" : ""}${clamped.toFixed(1)}°`;
  setNeedle($("targetNeedle"), clamped, 78);
  pendingDeg = clamped;
  if (immediate) {
    if (sendTimer) { clearTimeout(sendTimer); sendTimer = null; }
    flushTarget();
  } else if (!sendTimer) {
    sendTimer = setTimeout(flushTarget, 30);
  }
}

function initRangeUI(minDeg, maxDeg) {
  cfg.min_deg = minDeg;
  cfg.max_deg = maxDeg;
  $("angleSlider").min = minDeg;
  $("angleSlider").max = maxDeg;

  const ticks = $("sliderTicks");
  ticks.innerHTML = "";
  const steps = 4;
  for (let i = 0; i <= steps; i++) {
    const val = minDeg + ((maxDeg - minDeg) * i) / steps;
    const span = document.createElement("span");
    span.textContent = `${val > 0 ? "+" : ""}${val.toFixed(0)}°`;
    ticks.appendChild(span);
  }

  const row = $("presetRow");
  row.innerHTML = "";
  const presets = [-180, -90, -45, 0, 45, 90, 180].filter((p) => p >= minDeg && p <= maxDeg);
  for (const p of presets) {
    const btn = document.createElement("button");
    btn.textContent = p === 0 ? "0°" : `${p > 0 ? "+" : ""}${p}°`;
    btn.onclick = () => sendTarget(p, true);
    row.appendChild(btn);
  }
}

let initialized = false;
function renderState(s) {
  if (!initialized) {
    initialized = true;
    initRangeUI(s.min_deg, s.max_deg);
    $("angleSlider").value = s.target_deg;
    $("sliderReadout").textContent = `${s.target_deg >= 0 ? "+" : ""}${s.target_deg.toFixed(1)}°`;
    $("rpmSlider").value = s.rpm;
    $("rpmVal").textContent = `${s.rpm} RPM`;
    $("accelSlider").value = s.accel;
    $("accelVal").textContent = `${s.accel}`;
    $("gearInput").value = s.gear_ratio;
    $("offsetInput").value = s.zero_offset;
  }

  cfg.enabled = s.enabled;
  $("connInfo").textContent = `${s.port}  |  gear 1:${s.gear_ratio}  |  offset ${s.zero_offset}`;
  $("vActual").textContent = `${s.actual_deg >= 0 ? "+" : ""}${s.actual_deg.toFixed(2)}°`;
  $("vTarget").textContent = `${s.target_deg >= 0 ? "+" : ""}${s.target_deg.toFixed(1)}°`;
  $("vRaw").textContent = `${s.raw_position}`;
  $("vErr").textContent = `${s.position_error} counts`;
  $("vSpeed").textContent = `${s.speed_rpm} RPM`;
  $("vPower").textContent = `${s.bus_voltage_v.toFixed(2)} V / ${s.phase_current_ma} mA`;

  setNeedle($("actualNeedle"), s.actual_deg, 72);
  if (!dragging) {
    setNeedle($("targetNeedle"), s.target_deg, 78);
    if (!s.enabled) {
      const clamped = Math.max(cfg.min_deg, Math.min(cfg.max_deg, s.actual_deg));
      $("angleSlider").value = clamped;
      $("sliderReadout").textContent = `${clamped >= 0 ? "+" : ""}${clamped.toFixed(1)}°`;
    }
  }
  $("actualNeedle").setAttribute("stroke", s.enabled ? "#38bdf8" : "#64748b");
  $("enableBtn").textContent = s.enabled ? "Disable Motor" : "Enable Motor";

  const badge = $("stateBadge");
  if (s.stalled) {
    badge.textContent = "STALLED";
    badge.className = "badge err";
  } else if (!s.enabled) {
    badge.textContent = "DISABLED";
    badge.className = "badge disabled";
  } else if (s.in_position) {
    badge.textContent = "IN POSITION";
    badge.className = "badge ok";
  } else {
    badge.textContent = "MOVING";
    badge.className = "badge moving";
  }

  const err = $("errBanner");
  if (s.error) {
    err.style.display = "block";
    err.textContent = s.error;
  } else {
    err.style.display = "none";
  }
}

$("angleSlider").addEventListener("pointerdown", () => { dragging = true; });
window.addEventListener("pointerup", () => { dragging = false; });
$("angleSlider").addEventListener("input", (e) => sendTarget(Number(e.target.value), false));
$("angleSlider").addEventListener("change", (e) => sendTarget(Number(e.target.value), true));

$("rpmSlider").addEventListener("input", (e) => {
  $("rpmVal").textContent = `${e.target.value} RPM`;
  postJSON("/api/target", { rpm: Number(e.target.value), accel: Number($("accelSlider").value) });
});
$("accelSlider").addEventListener("input", (e) => {
  $("accelVal").textContent = `${e.target.value}`;
  postJSON("/api/target", { rpm: Number($("rpmSlider").value), accel: Number(e.target.value) });
});

$("enableBtn").onclick = () => postJSON("/api/action", { action: cfg.enabled ? "disable" : "enable" });
$("zeroHereBtn").onclick = async () => {
  await postJSON("/api/action", { action: "zero_here" });
  const r = await fetch("/api/state");
  const s = await r.json();
  $("offsetInput").value = s.zero_offset;
  $("angleSlider").value = 0;
  $("sliderReadout").textContent = "+0.0°";
};
$("stopBtn").onclick = () => postJSON("/api/action", { action: "stop" });
$("clearBtn").onclick = () => postJSON("/api/action", { action: "clear" });
$("applyCfgBtn").onclick = () => postJSON("/api/config", {
  gear_ratio: Number($("gearInput").value),
  zero_offset: Number($("offsetInput").value),
});

window.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" && e.target.type === "number") return;
  if (e.key === "ArrowLeft") { e.preventDefault(); sendTarget(Number($("angleSlider").value) - (e.shiftKey ? 10 : 1), true); }
  else if (e.key === "ArrowRight") { e.preventDefault(); sendTarget(Number($("angleSlider").value) + (e.shiftKey ? 10 : 1), true); }
  else if (e.key === "0") { sendTarget(0, true); }
  else if (e.key === " ") { e.preventDefault(); postJSON("/api/action", { action: cfg.enabled ? "disable" : "enable" }); }
});

const es = new EventSource("/api/events");
es.onmessage = (ev) => renderState(JSON.parse(ev.data));
es.onerror = () => {
  const badge = $("stateBadge");
  badge.textContent = "DISCONNECTED";
  badge.className = "badge err";
};
</script>
</body>
</html>
"""


class MotorBridge:
    """Thread-safe non-blocking serial bridge for real-time Web UI control."""

    def __init__(
        self,
        motor: PD42S1,
        *,
        min_deg: float,
        max_deg: float,
        rpm: int,
        accel: int,
        rate_hz: float,
    ) -> None:
        self.motor = motor
        self.min_deg = min_deg
        self.max_deg = max_deg
        self.poll_period = 1.0 / max(1.0, rate_hz)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._rpm = rpm
        self._accel = accel
        self._pending_action: str | None = None
        self._latest_error = ""

        # Switch to position mode once so each angle update is a single serial frame
        self.motor.set_work_mode(WorkMode.POSITION)
        self.motor.enable()
        st = self.motor.get_system_status()
        self._latest_status: SystemStatus = st
        self._enabled = st.enabled
        init_deg = st.output_position_degrees(self.motor.gear_ratio, self.motor.zero_offset)
        clamped = max(min_deg, min(max_deg, init_deg))
        self._desired_deg: float = clamped
        self._last_sent_deg: float = clamped

        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()

    def set_target(
        self,
        *,
        deg: float | None = None,
        rpm: int | None = None,
        accel: int | None = None,
    ) -> None:
        with self._lock:
            if deg is not None:
                self._desired_deg = max(self.min_deg, min(self.max_deg, float(deg)))
            if rpm is not None:
                self._rpm = max(1, min(6000, int(rpm)))
            if accel is not None:
                self._accel = max(0, min(200, int(accel)))

    def trigger_action(self, action: str) -> None:
        with self._lock:
            self._pending_action = action

    def update_config(
        self, *, gear_ratio: float | None = None, zero_offset: int | None = None
    ) -> None:
        with self._lock:
            if gear_ratio is not None and gear_ratio > 0:
                self.motor.gear_ratio = float(gear_ratio)
            if zero_offset is not None:
                self.motor.zero_offset = int(zero_offset)
            cur = self._latest_status.output_position_degrees(
                self.motor.gear_ratio, self.motor.zero_offset
            )
            clamped = max(self.min_deg, min(self.max_deg, cur))
            self._desired_deg = clamped
            self._last_sent_deg = clamped

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            st = self._latest_status
            gr = self.motor.gear_ratio
            off = self.motor.zero_offset
            return {
                "port": self.motor.port,
                "min_deg": self.min_deg,
                "max_deg": self.max_deg,
                "gear_ratio": gr,
                "zero_offset": off,
                "rpm": self._rpm,
                "accel": self._accel,
                "target_deg": round(self._desired_deg, 2),
                "actual_deg": round(st.output_position_degrees(gr, off), 3),
                "raw_position": st.position,
                "position_error": st.position_error,
                "speed_rpm": st.speed_rpm,
                "bus_voltage_v": round(st.bus_voltage_v, 2),
                "phase_current_ma": st.phase_current_ma,
                "enabled": st.enabled,
                "in_position": st.in_position,
                "stalled": st.stalled,
                "error": self._latest_error,
            }

    def close(self) -> None:
        self._stop_event.set()
        self._worker.join(timeout=1.5)

    def _loop(self) -> None:
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            try:
                with self._lock:
                    action = self._pending_action
                    self._pending_action = None
                    desired = self._desired_deg
                    last_sent = self._last_sent_deg
                    rpm = self._rpm
                    accel = self._accel
                    enabled = self._enabled

                if action == "disable":
                    self.motor.disable()
                    with self._lock:
                        self._enabled = False
                elif action == "enable":
                    self.motor.enable()
                    self.motor.set_work_mode(WorkMode.POSITION)
                    cur_deg = self.motor.get_position_degrees()
                    clamped = max(self.min_deg, min(self.max_deg, cur_deg))
                    with self._lock:
                        self._enabled = True
                        self._desired_deg = clamped
                        self._last_sent_deg = clamped
                elif action == "zero_here":
                    self.motor.set_zero_offset_here()
                    with self._lock:
                        self._desired_deg = 0.0
                        self._last_sent_deg = 0.0
                elif action == "stop":
                    cur_deg = self.motor.get_position_degrees()
                    self.motor.move_absolute_degrees(
                        cur_deg, speed_rpm=rpm, acceleration=200, wait=False
                    )
                    clamped = max(self.min_deg, min(self.max_deg, cur_deg))
                    with self._lock:
                        self._desired_deg = clamped
                        self._last_sent_deg = clamped
                elif action == "clear":
                    self.motor.clear_status()
                    self.motor.unlock_stall()
                    self.motor.set_work_mode(WorkMode.POSITION)

                if enabled and action is None and abs(desired - last_sent) >= 0.05:
                    self.motor.move_absolute_degrees(
                        desired, speed_rpm=rpm, acceleration=accel, wait=False
                    )
                    with self._lock:
                        self._last_sent_deg = desired

                st = self.motor.get_system_status()
                with self._lock:
                    self._latest_status = st
                    self._enabled = st.enabled
                    self._latest_error = ""
            except (PD42S1Error, OSError) as exc:
                with self._lock:
                    self._latest_error = str(exc)

            sleep_for = self.poll_period - (time.monotonic() - t0)
            if sleep_for > 0:
                self._stop_event.wait(sleep_for)


def make_handler(bridge: MotorBridge) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, data: Any, status: int = HTTPStatus.OK) -> None:
            raw = json.dumps(data).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            if self.path == "/" or self.path.startswith("/?"):
                body = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/state":
                self._send_json(bridge.snapshot())
            elif self.path == "/api/events":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while not bridge._stop_event.is_set():
                        payload = f"data: {json.dumps(bridge.snapshot())}\n\n".encode("utf-8")
                        self.wfile.write(payload)
                        self.wfile.flush()
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            try:
                body = self._read_json()
            except ValueError:
                self._send_json({"error": "invalid JSON"}, HTTPStatus.BAD_REQUEST)
                return

            if self.path == "/api/target":
                bridge.set_target(
                    deg=body.get("deg"),
                    rpm=body.get("rpm"),
                    accel=body.get("accel"),
                )
                self._send_json({"ok": True})
            elif self.path == "/api/action":
                action = body.get("action")
                if action not in ("enable", "disable", "zero_here", "stop", "clear"):
                    self._send_json({"error": "unknown action"}, HTTPStatus.BAD_REQUEST)
                    return
                bridge.trigger_action(action)
                self._send_json({"ok": True})
            elif self.path == "/api/config":
                bridge.update_config(
                    gear_ratio=body.get("gear_ratio"),
                    zero_offset=body.get("zero_offset"),
                )
                self._send_json({"ok": True})
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Real-time Web UI angle slider for the ALIENTEK PD42S1."
    )
    parser.add_argument("-p", "--port", default=None, help="Serial port (auto-detected if omitted)")
    parser.add_argument("-a", "--address", type=int, default=DEFAULT_ADDRESS, help="Slave address (default: 1)")
    parser.add_argument("-b", "--baudrate", type=int, default=DEFAULT_BAUDRATE, help="Baudrate (default: 115200)")
    parser.add_argument("-g", "--gear-ratio", type=float, default=4.0, help="Gear ratio (default: 4.0)")
    parser.add_argument("-o", "--offset", type=int, default=27308, help="Zero offset in raw counts (default: 27308)")
    parser.add_argument("--min-deg", type=float, default=-180.0, help="Slider minimum angle (default: -180)")
    parser.add_argument("--max-deg", type=float, default=180.0, help="Slider maximum angle (default: 180)")
    parser.add_argument("--rpm", type=int, default=300, help="Initial motor speed in RPM (default: 300)")
    parser.add_argument("--accel", type=int, default=80, help="Initial acceleration 0..200 (default: 80)")
    parser.add_argument("--rate", type=float, default=25.0, help="Serial update rate in Hz (default: 25)")
    parser.add_argument("--host", default="127.0.0.1", help="HTTP bind host (default: 127.0.0.1)")
    parser.add_argument("--http-port", type=int, default=8765, help="HTTP port (default: 8765)")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open the web browser")
    args = parser.parse_args()

    with PD42S1(
        args.port,
        address=args.address,
        baudrate=args.baudrate,
        gear_ratio=args.gear_ratio,
        zero_offset=args.offset,
        auto_switch_mode=False,
    ) as motor:
        bridge = MotorBridge(
            motor,
            min_deg=args.min_deg,
            max_deg=args.max_deg,
            rpm=args.rpm,
            accel=args.accel,
            rate_hz=args.rate,
        )
        server = ThreadingHTTPServer((args.host, args.http_port), make_handler(bridge))
        url = f"http://{args.host}:{args.http_port}"
        print(f"PD42S1 Web UI running at {url} (serial: {motor.port}). Press Ctrl+C to quit.")
        if not args.no_browser:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("\nShutting down...")
        finally:
            server.shutdown()
            server.server_close()
            bridge.close()


if __name__ == "__main__":
    main()
