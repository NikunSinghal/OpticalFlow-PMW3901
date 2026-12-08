#!/usr/bin/env python3
"""Real-time LiteWing PMW3901MB + VL53L1X ToF telemetry, Kalman fusion, and visualization."""

from __future__ import annotations

import argparse
import csv
import json
import math
import queue
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from typing import Optional

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import FancyBboxPatch
import numpy as np

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


RAD_PER_COUNT = (4.2 * math.pi / 180.0) / 30.0  # 0.00244346095 rad/count


@dataclass
class FlowPacket:
    """Single parsed telemetry frame from STM32 USB CDC ($FLOW) or demo generator."""

    t_s: float
    dx: int
    dy: int
    squal: int
    shutter: int
    tof_mm: int
    tof_status: int
    z_fused_m: float
    vx_mps: float
    vy_mps: float
    vz_mps: float
    px_m: float
    py_m: float
    quality_pct: int


class PythonKalmanFusion:
    """Mirror of STM32 C Kalman fusion for offline/online tuning and comparison."""

    def __init__(
        self,
        scale_x: float = 1.0,
        scale_y: float = 1.0,
        swap_xy: bool = False,
        invert_x: bool = False,
        invert_y: bool = False,
    ) -> None:
        self.scale_x = scale_x
        self.scale_y = scale_y
        self.swap_xy = swap_xy
        self.invert_x = invert_x
        self.invert_y = invert_y

        self.min_squal = 14
        self.max_shutter = 0x1F00
        self.min_height_m = 0.025
        self.max_height_m = 4.00

        self.z = 0.15
        self.vz = 0.0
        self.Pz = np.diag([0.25, 0.25]).astype(float)
        self.z_init = False
        self.tof_outliers = 0

        self.px = 0.0
        self.vx = 0.0
        self.Px = np.diag([0.01, 0.10]).astype(float)

        self.py = 0.0
        self.vy = 0.0
        self.Py = np.diag([0.01, 0.10]).astype(float)

    @staticmethod
    def _predict(pos: float, vel: float, P: np.ndarray, dt: float, sigma_a: float) -> tuple[float, float]:
        pos = pos + vel * dt
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        q = sigma_a * sigma_a
        p00, p01 = P[0, 0], P[0, 1]
        p10, p11 = P[1, 0], P[1, 1]
        P[0, 0] = p00 + dt * (p10 + p01) + dt2 * p11 + 0.25 * dt4 * q
        P[0, 1] = p01 + dt * p11 + 0.5 * dt3 * q
        P[1, 0] = p10 + dt * p11 + 0.5 * dt3 * q
        P[1, 1] = p11 + dt2 * q
        return pos, vel

    @staticmethod
    def _update_pos(pos: float, vel: float, P: np.ndarray, meas: float, r_var: float) -> tuple[float, float]:
        y = meas - pos
        s = P[0, 0] + r_var
        if s <= 1e-9:
            return pos, vel
        k0, k1 = P[0, 0] / s, P[1, 0] / s
        pos += k0 * y
        vel += k1 * y
        p00, p01 = P[0, 0], P[0, 1]
        P[0, 0] = p00 - k0 * p00
        P[0, 1] = p01 - k0 * p01
        P[1, 0] -= k1 * p00
        P[1, 1] -= k1 * p01
        return pos, vel

    @staticmethod
    def _update_vel(pos: float, vel: float, P: np.ndarray, meas: float, r_var: float) -> tuple[float, float]:
        y = meas - vel
        s = P[1, 1] + r_var
        if s <= 1e-9:
            return pos, vel
        k0, k1 = P[0, 1] / s, P[1, 1] / s
        pos += k0 * y
        vel += k1 * y
        p10, p11 = P[1, 0], P[1, 1]
        P[0, 0] -= k0 * p10
        P[0, 1] -= k0 * p11
        P[1, 0] -= k1 * p10
        P[1, 1] -= k1 * p11
        return pos, vel

    def update(self, pkt: FlowPacket, dt: float) -> FlowPacket:
        dt = float(np.clip(dt, 0.001, 0.50))
        self.z, self.vz = self._predict(self.z, self.vz, self.Pz, dt, 1.5)

        z_raw = pkt.tof_mm * 0.001
        if 0.02 <= z_raw <= self.max_height_m and pkt.tof_status in (0, 1):
            sigma_z = 0.015 * (1.0 if pkt.tof_status == 0 else 4.0)
            r_z = sigma_z * sigma_z
            if not self.z_init:
                self.z, self.vz = z_raw, 0.0
                self.z_init = True
                self.tof_outliers = 0
            else:
                innov = z_raw - self.z
                s = self.Pz[0, 0] + r_z
                nis = (innov * innov) / s if s > 1e-9 else 0.0
                if nis <= 25.0 or self.tof_outliers >= 2:
                    self.z, self.vz = self._update_pos(self.z, self.vz, self.Pz, z_raw, r_z)
                    self.tof_outliers = 0
                else:
                    self.tof_outliers += 1

        self.z = float(np.clip(self.z, 0.02, self.max_height_m))

        _, self.vx = self._predict(self.px, self.vx, self.Px, dt, 10.0)
        _, self.vy = self._predict(self.py, self.vy, self.Py, dt, 10.0)

        dx = float(pkt.dy if self.swap_xy else pkt.dx)
        dy = float(pkt.dx if self.swap_xy else pkt.dy)
        if self.invert_x:
            dx = -dx
        if self.invert_y:
            dy = -dy

        dpx_meas = dx * RAD_PER_COUNT * self.z * self.scale_x
        dpy_meas = dy * RAD_PER_COUNT * self.z * self.scale_y
        vx_raw = dpx_meas / dt
        vy_raw = dpy_meas / dt

        quality_pct = 0
        if (
            pkt.squal >= self.min_squal
            and pkt.shutter < self.max_shutter
            and self.z >= self.min_height_m
            and abs(vx_raw) <= 15.0
            and abs(vy_raw) <= 15.0
        ):
            squal_norm = float(np.clip((pkt.squal - self.min_squal) / 90.0, 0.1, 1.0))
            quality_pct = int(round(100.0 * squal_norm * (1.0 if self.z_init else 0.4)))
            self.px += dpx_meas
            self.py += dpy_meas
            r_v = (0.045 / squal_norm + 0.25 * math.sqrt(max(self.Pz[0, 0], 0.0))) ** 2
            _, self.vx = self._update_vel(self.px, self.vx, self.Px, vx_raw, r_v)
            _, self.vy = self._update_vel(self.py, self.vy, self.Py, vy_raw, r_v)
        else:
            damp = math.exp(-dt / 0.12)
            self.vx *= damp
            self.vy *= damp

        return FlowPacket(
            t_s=pkt.t_s,
            dx=pkt.dx,
            dy=pkt.dy,
            squal=pkt.squal,
            shutter=pkt.shutter,
            tof_mm=pkt.tof_mm,
            tof_status=pkt.tof_status,
            z_fused_m=self.z,
            vx_mps=self.vx,
            vy_mps=self.vy,
            vz_mps=self.vz,
            px_m=self.px,
            py_m=self.py,
            quality_pct=quality_pct,
        )


class JsonStreamAccumulator:
    """Tracks elapsed time, velocity, and integrated position for compact JSON frames."""

    def __init__(self) -> None:
        self._t0: Optional[float] = None
        self._last_t: Optional[float] = None
        self._px: float = 0.0
        self._py: float = 0.0

    def reset(self) -> None:
        self._t0 = None
        self._last_t = None
        self._px = 0.0
        self._py = 0.0

    def _next_time(self, ts: float, has_explicit_t: bool) -> tuple[float, float]:
        if has_explicit_t:
            t_s = ts
        else:
            if self._t0 is None:
                self._t0 = ts
            t_s = ts - self._t0
        dt = max(0.001, min(0.5, ts - self._last_t)) if self._last_t is not None else 0.02
        self._last_t = ts
        return t_s, dt

    def step_flow(self, fx: int, fy: int, h: float, ts: float, has_explicit_t: bool = False) -> FlowPacket:
        t_s, dt = self._next_time(ts, has_explicit_t)
        dpx = fx * RAD_PER_COUNT * h
        dpy = fy * RAD_PER_COUNT * h
        self._px += dpx
        self._py += dpy
        return FlowPacket(
            t_s=t_s,
            dx=fx,
            dy=fy,
            squal=0,
            shutter=0,
            tof_mm=int(round(max(0.0, h) * 1000.0)),
            tof_status=0,
            z_fused_m=h,
            vx_mps=dpx / dt,
            vy_mps=dpy / dt,
            vz_mps=0.0,
            px_m=self._px,
            py_m=self._py,
            quality_pct=0,
        )

    def step_vel(self, vx: float, vy: float, h: float, ts: float, has_explicit_t: bool = False) -> FlowPacket:
        t_s, dt = self._next_time(ts, has_explicit_t)
        if self._last_t is not None:
            self._px += vx * dt
            self._py += vy * dt
        return FlowPacket(
            t_s=t_s,
            dx=0,
            dy=0,
            squal=0,
            shutter=0,
            tof_mm=int(round(max(0.0, h) * 1000.0)),
            tof_status=0,
            z_fused_m=h,
            vx_mps=vx,
            vy_mps=vy,
            vz_mps=0.0,
            px_m=self._px,
            py_m=self._py,
            quality_pct=0,
        )


def parse_json_line(
    line: str,
    acc: Optional[JsonStreamAccumulator] = None,
    now_mono: Optional[float] = None,
) -> Optional[FlowPacket]:
    """Parse a compact NDJSON telemetry line: {"t":...,"fx":...,"fy":...,"h":...}."""
    s = line.strip()
    if not s.startswith("{"):
        return None
    try:
        obj = json.loads(s)
    except json.JSONDecodeError:
        return None
    if not isinstance(obj, dict) or "h" not in obj:
        return None
    try:
        h = float(obj["h"])
    except (TypeError, ValueError):
        return None
    if not math.isfinite(h):
        return None

    has_explicit_t = False
    if "t" in obj:
        try:
            t_ms = float(obj["t"])
        except (TypeError, ValueError):
            return None
        if not math.isfinite(t_ms):
            return None
        ts = t_ms * 0.001
        has_explicit_t = True
    else:
        ts = time.monotonic() if now_mono is None else now_mono

    if "fx" in obj and "fy" in obj:
        try:
            fx = int(obj["fx"])
            fy = int(obj["fy"])
        except (TypeError, ValueError):
            return None
        if acc is not None:
            return acc.step_flow(fx, fy, h, ts, has_explicit_t=has_explicit_t)
        return FlowPacket(
            t_s=ts if has_explicit_t else 0.0,
            dx=fx,
            dy=fy,
            squal=0,
            shutter=0,
            tof_mm=int(round(max(0.0, h) * 1000.0)),
            tof_status=0,
            z_fused_m=h,
            vx_mps=(fx * RAD_PER_COUNT * h) / 0.02,
            vy_mps=(fy * RAD_PER_COUNT * h) / 0.02,
            vz_mps=0.0,
            px_m=0.0,
            py_m=0.0,
            quality_pct=0,
        )

    if "vx" in obj and "vy" in obj:
        try:
            vx = float(obj["vx"])
            vy = float(obj["vy"])
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(vx) and math.isfinite(vy)):
            return None
        if acc is not None:
            return acc.step_vel(vx, vy, h, ts, has_explicit_t=has_explicit_t)
        return FlowPacket(
            t_s=ts if has_explicit_t else 0.0,
            dx=0,
            dy=0,
            squal=0,
            shutter=0,
            tof_mm=int(round(max(0.0, h) * 1000.0)),
            tof_status=0,
            z_fused_m=h,
            vx_mps=vx,
            vy_mps=vy,
            vz_mps=0.0,
            px_m=0.0,
            py_m=0.0,
            quality_pct=0,
        )

    return None


def parse_flow_line(line: str) -> Optional[FlowPacket]:
    """Parse a $FLOW CSV telemetry line from STM32."""
    if not line.startswith("$FLOW,"):
        return None
    parts = line.strip().split(",")
    if len(parts) != 15:
        return None
    try:
        return FlowPacket(
            t_s=int(parts[1]) * 0.001,
            dx=int(parts[2]),
            dy=int(parts[3]),
            squal=int(parts[4]),
            shutter=int(parts[5]),
            tof_mm=int(parts[6]),
            tof_status=int(parts[7]),
            z_fused_m=float(parts[8]),
            vx_mps=float(parts[9]),
            vy_mps=float(parts[10]),
            vz_mps=float(parts[11]),
            px_m=float(parts[12]),
            py_m=float(parts[13]),
            quality_pct=int(parts[14]),
        )
    except ValueError:
        return None


TOF_STATUS_LABELS = {0: "OK", 1: "SIGMA", 2: "SIG_FAIL", 4: "OOB", 7: "WRAP", 255: "INIT"}
COLOR_OK = "#69f0ae"
COLOR_WARN = "#ffab40"
COLOR_ERR = "#ff5252"
COLOR_INFO = "#40c4ff"
COLOR_MUTED = "#90a4ae"


@dataclass
class CommTelemetry:
    """Snapshot of MCU <-> sensor and MCU <-> host communication health."""

    mode: str = "serial"
    hw_label: str = "Initializing..."
    serial_connected: bool = False
    serial_error: Optional[str] = None
    status_received: bool = False
    last_status_mono: Optional[float] = None
    last_flow_mono: Optional[float] = None
    pmw_ok: Optional[bool] = None
    tof_ok: Optional[bool] = None
    pmw_id: Optional[int] = None
    tof_id: Optional[int] = None
    pmw_age_ms: Optional[int] = None
    tof_age_ms: Optional[int] = None
    pmw_rx_total: Optional[int] = None
    tof_rx_total: Optional[int] = None
    pmw_rx_hz: Optional[float] = None
    tof_rx_hz: Optional[float] = None
    tof_err: Optional[int] = None
    i2c_err: Optional[int] = None
    raw_status: str = ""
    json_stream: bool = False


@dataclass
class CardStatus:
    """Visual state for a single communication status card."""

    badge: str
    color: str
    line1: str
    line2: str
    healthy: bool


def parse_status_line(line: str) -> Optional[dict[str, int]]:
    """Parse a $STATUS key=value telemetry line from STM32."""
    if not line.startswith("$STATUS,"):
        return None
    parsed: dict[str, int] = {}
    for token in line[8:].strip().split(","):
        if "=" not in token:
            continue
        key, val = token.split("=", 1)
        key = key.strip()
        if not key:
            continue
        try:
            parsed[key] = int(val.strip(), 0)
        except ValueError:
            continue
    return parsed if parsed else None


def update_comm_from_status(
    comm: CommTelemetry,
    parsed: dict[str, int],
    raw_line: str,
    now_mono: float,
) -> None:
    """Update CommTelemetry fields from a parsed $STATUS dictionary."""
    prev_t = comm.last_status_mono
    dt = (now_mono - prev_t) if prev_t is not None else 0.0

    if "pmw" in parsed:
        comm.pmw_ok = parsed["pmw"] == 1
    if "tof" in parsed:
        comm.tof_ok = parsed["tof"] == 1
    if "pmw_id" in parsed:
        comm.pmw_id = parsed["pmw_id"]
    if "tof_id" in parsed:
        comm.tof_id = parsed["tof_id"]
    if "pmw_age" in parsed:
        comm.pmw_age_ms = parsed["pmw_age"]
    if "tof_age" in parsed:
        comm.tof_age_ms = parsed["tof_age"]
    if "tof_err" in parsed:
        comm.tof_err = parsed["tof_err"]
    if "i2c_err" in parsed:
        comm.i2c_err = parsed["i2c_err"]

    if "pmw_rx" in parsed:
        new_rx = parsed["pmw_rx"]
        if dt > 0.1 and comm.pmw_rx_total is not None and new_rx >= comm.pmw_rx_total:
            comm.pmw_rx_hz = (new_rx - comm.pmw_rx_total) / dt
        comm.pmw_rx_total = new_rx

    if "tof_rx" in parsed:
        new_rx = parsed["tof_rx"]
        if dt > 0.1 and comm.tof_rx_total is not None and new_rx >= comm.tof_rx_total:
            comm.tof_rx_hz = (new_rx - comm.tof_rx_total) / dt
        comm.tof_rx_total = new_rx

    comm.status_received = True
    comm.last_status_mono = now_mono
    comm.raw_status = raw_line[8:].strip()


def _fmt_hex(val: Optional[int], digits: int) -> str:
    return f"0x{val:0{digits}X}" if val is not None else "--"


def _fmt_age_ms(age_ms: Optional[int]) -> str:
    if age_ms is None:
        return "--"
    if age_ms >= 99999:
        return "never"
    return f"{age_ms}ms"


def _fmt_tof_fault(tof_err: Optional[int], i2c_err: Optional[int]) -> Optional[str]:
    err_names = {
        1: "No ACK @0x29 (Check SDA/SCL/XSHUT)",
        2: "I2C write failed during reset",
        3: "VL53L1X boot timeout",
        4: "Model ID mismatch",
        5: "Config write failed",
        6: "StartRanging failed",
        7: "Runtime I2C read error",
        8: "Data timeout (>1.5s)",
    }
    if tof_err is None or tof_err == 0:
        return None
    base = err_names.get(tof_err, f"Err {tof_err}")
    if i2c_err:
        flags = [name for bit, name in ((0x01, "BERR"), (0x02, "ARLO"), (0x04, "NACK"), (0x20, "TMO")) if i2c_err & bit]
        flag_str = "+".join(flags) if flags else f"0x{i2c_err:02X}"
        return f"{base} [{flag_str}]"
    return base


def _eval_sensor_card(
    *,
    bus_label: str,
    expected_id: int,
    id_digits: int,
    max_age_ms: int,
    link_alive: bool,
    status_stale: bool,
    comm: CommTelemetry,
    sensor_ok: Optional[bool],
    chip_id: Optional[int],
    age_ms: Optional[int],
    rx_hz: Optional[float],
    live_metric: str,
    fallback_active: bool,
    fault_hint: Optional[str] = None,
) -> CardStatus:
    """Evaluate communication health card for either PMW3901MB or VL53L1X."""
    exp_str = _fmt_hex(expected_id, id_digits)
    id_str = _fmt_hex(chip_id, id_digits)

    if comm.mode == "demo":
        rate_str = f"{rx_hz:.0f}Hz" if rx_hz is not None else "sim"
        return CardStatus(
            badge="SIMULATED",
            color=COLOR_INFO,
            line1=f"{bus_label} | ID {id_str} (exp {exp_str})",
            line2=f"RX {rate_str} | {live_metric}",
            healthy=True,
        )

    if comm.mode == "replay":
        badge = "LOG OK" if fallback_active else "LOG NO DATA"
        color = COLOR_INFO if fallback_active else COLOR_WARN
        return CardStatus(
            badge=badge,
            color=color,
            line1=f"{bus_label} | CSV Replay ($STATUS N/A)",
            line2=live_metric,
            healthy=fallback_active,
        )

    if not link_alive:
        return CardStatus(
            badge="NO MCU LINK",
            color=COLOR_MUTED,
            line1=f"{bus_label} | ID -- (exp {exp_str})",
            line2="Waiting for STM32 telemetry...",
            healthy=False,
        )

    if not comm.status_received:
        if comm.json_stream:
            return CardStatus(
                badge="JSON MODE",
                color=COLOR_INFO,
                line1=f"{bus_label} | Streaming JSON (t, fx, fy, h)",
                line2=live_metric,
                healthy=True,
            )
        if fallback_active:
            return CardStatus(
                badge="DATA ACTIVE",
                color=COLOR_WARN,
                line1=f"{bus_label} | Waiting for $STATUS...",
                line2=live_metric,
                healthy=False,
            )
        return CardStatus(
            badge="CHECKING",
            color=COLOR_WARN,
            line1=f"{bus_label} | Waiting for $STATUS...",
            line2="No sensor status received yet",
            healthy=False,
        )

    if status_stale:
        return CardStatus(
            badge="STALE",
            color=COLOR_WARN,
            line1=f"{bus_label} | ID {id_str} (exp {exp_str})",
            line2="$STATUS heartbeat timed out (>3.5s)",
            healthy=False,
        )

    id_mismatch = chip_id is not None and chip_id != expected_id
    if sensor_ok is False or id_mismatch:
        if fault_hint:
            detail = fault_hint
        else:
            reason = "ID mismatch" if id_mismatch and chip_id not in (None, 0) else "No response / Init fail"
            detail = f"{reason} | age {_fmt_age_ms(age_ms)}"
        return CardStatus(
            badge="COMM FAULT",
            color=COLOR_ERR,
            line1=f"{bus_label} | ID {id_str} (exp {exp_str})",
            line2=detail,
            healthy=False,
        )

    if age_ms is not None and age_ms > max_age_ms:
        return CardStatus(
            badge="STALE",
            color=COLOR_WARN,
            line1=f"{bus_label} | ID {id_str} (exp {exp_str})",
            line2=f"No recent samples | age {_fmt_age_ms(age_ms)}",
            healthy=False,
        )

    if age_ms is None and not fallback_active:
        return CardStatus(
            badge="NO SAMPLES",
            color=COLOR_WARN,
            line1=f"{bus_label} | ID {id_str} (exp {exp_str})",
            line2=live_metric,
            healthy=False,
        )

    rate_part = f"{rx_hz:.0f}Hz" if rx_hz is not None else "OK"
    age_part = f" {_fmt_age_ms(age_ms)}" if age_ms is not None else ""
    return CardStatus(
        badge="COMM OK",
        color=COLOR_OK,
        line1=f"{bus_label} | ID {id_str} (Verified)",
        line2=f"RX {rate_part}{age_part} | {live_metric}",
        healthy=True,
    )


def evaluate_comm_cards(
    comm: CommTelemetry,
    latest_pkt: Optional[FlowPacket],
    stream_hz: float,
    now_mono: float,
) -> tuple[CardStatus, CardStatus, CardStatus, tuple[str, str]]:
    """Compute status cards for Optical Flow, ToF, MCU Link, and overall summary."""
    # 1. MCU -> Host Link card
    if comm.mode == "demo":
        link_alive = True
        status_stale = False
        link_card = CardStatus(
            badge="DEMO",
            color=COLOR_INFO,
            line1=f"Source: Synthetic | {stream_hz:.1f} Hz",
            line2="Simulated PMW3901MB + VL53L1X stream",
            healthy=True,
        )
    elif comm.mode == "replay":
        link_alive = True
        status_stale = False
        link_card = CardStatus(
            badge="REPLAY",
            color=COLOR_INFO,
            line1=f"CSV: {comm.hw_label[-24:]}",
            line2=f"Playback rate: {stream_hz:.1f} Hz",
            healthy=True,
        )
    elif comm.serial_error:
        link_alive = False
        status_stale = True
        err_short = comm.serial_error[:34]
        link_card = CardStatus(
            badge="ERROR",
            color=COLOR_ERR,
            line1=f"Port: {comm.hw_label}",
            line2=f"Serial: {err_short}",
            healthy=False,
        )
    elif not comm.serial_connected:
        link_alive = False
        status_stale = True
        link_card = CardStatus(
            badge="CONNECTING",
            color=COLOR_WARN,
            line1=f"Port: {comm.hw_label}",
            line2="Opening STM32 USB CDC...",
            healthy=False,
        )
    else:
        flow_age = (now_mono - comm.last_flow_mono) if comm.last_flow_mono is not None else None
        stat_age = (now_mono - comm.last_status_mono) if comm.last_status_mono is not None else None
        ages = [a for a in (flow_age, stat_age) if a is not None]
        min_age = min(ages) if ages else None
        status_stale = stat_age is None or stat_age > 3.5

        if min_age is None:
            link_alive = False
            link_card = CardStatus(
                badge="WAITING",
                color=COLOR_WARN,
                line1=f"Port: {comm.hw_label} | 0.0 Hz",
                line2="No $FLOW or $STATUS packets yet",
                healthy=False,
            )
        elif min_age > 3.0:
            link_alive = False
            link_card = CardStatus(
                badge="TIMEOUT",
                color=COLOR_ERR,
                line1=f"Port: {comm.hw_label} | 0.0 Hz",
                line2=f"MCU silent for {min_age:.1f}s",
                healthy=False,
            )
        else:
            link_alive = True
            f_str = f"{flow_age * 1000:.0f}ms" if flow_age is not None else "none"
            s_str = f"{stat_age:.1f}s" if stat_age is not None else "none"
            if comm.json_stream:
                link_card = CardStatus(
                    badge="JSON STREAM",
                    color=COLOR_INFO,
                    line1=f"Port: {comm.hw_label} | {stream_hz:.1f} Hz",
                    line2='NDJSON {"t","fx","fy","h"} active',
                    healthy=True,
                )
            elif flow_age is None or flow_age > 1.0:
                link_card = CardStatus(
                    badge="STATUS ONLY",
                    color=COLOR_WARN,
                    line1=f"Port: {comm.hw_label} | {stream_hz:.1f} Hz",
                    line2=f"$FLOW: {f_str} | $STATUS: {s_str} ago",
                    healthy=True,
                )
            else:
                link_card = CardStatus(
                    badge="CONNECTED",
                    color=COLOR_OK,
                    line1=f"Port: {comm.hw_label} | {stream_hz:.1f} Hz",
                    line2=f"$FLOW: {f_str} | $STATUS: {s_str} ago",
                    healthy=True,
                )

    # 2. Optical Flow card
    if latest_pkt is not None:
        if comm.json_stream:
            pmw_metric = f"fx={latest_pkt.dx:+d} fy={latest_pkt.dy:+d} (raw 20ms)"
            pmw_fallback = True
        else:
            low_tex = " (LowTex)" if latest_pkt.squal < 14 else ""
            pmw_metric = f"SQ={latest_pkt.squal}{low_tex} Sht={latest_pkt.shutter}"
            pmw_fallback = (latest_pkt.squal > 0) or (latest_pkt.shutter > 0)
    else:
        pmw_metric = "No $FLOW frame yet"
        pmw_fallback = False

    pmw_card = _eval_sensor_card(
        bus_label="SPI1 (PA4-7)",
        expected_id=0x49,
        id_digits=2,
        max_age_ms=500,
        link_alive=link_alive,
        status_stale=status_stale,
        comm=comm,
        sensor_ok=comm.pmw_ok,
        chip_id=comm.pmw_id,
        age_ms=comm.pmw_age_ms,
        rx_hz=comm.pmw_rx_hz,
        live_metric=pmw_metric,
        fallback_active=pmw_fallback,
    )

    # 3. ToF card
    if latest_pkt is not None:
        st_lbl = TOF_STATUS_LABELS.get(latest_pkt.tof_status, str(latest_pkt.tof_status))
        tof_metric = f"{latest_pkt.tof_mm}mm ({st_lbl})"
        tof_fallback = latest_pkt.tof_status != 255
    else:
        tof_metric = "No $FLOW frame yet"
        tof_fallback = False

    tof_card = _eval_sensor_card(
        bus_label="I2C1 (PB6-7)",
        expected_id=0xEACC,
        id_digits=4,
        max_age_ms=1000,
        link_alive=link_alive,
        status_stale=status_stale,
        comm=comm,
        sensor_ok=comm.tof_ok,
        chip_id=comm.tof_id,
        age_ms=comm.tof_age_ms,
        rx_hz=comm.tof_rx_hz,
        live_metric=tof_metric,
        fallback_active=tof_fallback,
        fault_hint=_fmt_tof_fault(comm.tof_err, comm.i2c_err),
    )

    # 4. Overall summary banner
    if comm.mode == "demo":
        overall = ("DEMO MODE — Simulated Optical Flow (SPI1) & ToF (I2C1) ↔ MCU OK", COLOR_INFO)
    elif comm.mode == "replay":
        overall = ("CSV REPLAY — Historical sensor logs (live $STATUS unavailable)", COLOR_INFO)
    elif not link_alive:
        overall = (f"MCU LINK OFFLINE — {link_card.badge}: {link_card.line2}", COLOR_ERR if comm.serial_error else COLOR_WARN)
    elif comm.json_stream and link_alive:
        overall = ("JSON STREAM MODE — Streaming {t, fx, fy, h} over USB CDC", COLOR_INFO)
    elif pmw_card.healthy and tof_card.healthy:
        overall = ("ALL LINKS OK — Optical Flow (SPI1) & ToF (I2C1) communicating with MCU", COLOR_OK)
    elif not pmw_card.healthy and not tof_card.healthy:
        overall = (f"BUS FAULT — Optical Flow ({pmw_card.badge}) & ToF ({tof_card.badge}) not communicating", COLOR_ERR)
    elif not pmw_card.healthy:
        overall = (f"OPTICAL FLOW ISSUE — PMW3901MB SPI1: {pmw_card.badge}", COLOR_ERR if pmw_card.color == COLOR_ERR else COLOR_WARN)
    else:
        overall = (f"ToF ISSUE — VL53L1X I2C1: {tof_card.badge}", COLOR_ERR if tof_card.color == COLOR_ERR else COLOR_WARN)

    return pmw_card, tof_card, link_card, overall


def auto_detect_port() -> Optional[str]:
    """Find an STM32 Virtual COM Port if available."""
    if serial is None:
        return None
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = f"{p.description} {p.manufacturer or ''}".lower()
        if "stm" in desc or "virtual com" in desc or (p.vid == 0x0483):
            return p.device
    return ports[0].device if ports else None


def serial_reader_worker(
    port: str,
    baud: int,
    out_q: queue.Queue[FlowPacket],
    comm_ref: CommTelemetry,
    comm_lock: threading.Lock,
    stop_evt: threading.Event,
    csv_path: Optional[str],
    json_only: bool = False,
) -> None:
    """Background thread reading STM32 USB CDC telemetry (requests test mode unless json_only)."""
    if serial is None:
        with comm_lock:
            comm_ref.hw_label = port
            comm_ref.serial_error = "pyserial missing (pip install pyserial)"
        return

    csv_file = None
    csv_writer = None
    if csv_path:
        csv_file = open(csv_path, "w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            [
                "t_s", "dx", "dy", "squal", "shutter", "tof_mm", "tof_status",
                "z_fused_m", "vx_mps", "vy_mps", "vz_mps", "px_m", "py_m", "quality_pct",
            ]
        )

    json_acc = JsonStreamAccumulator()
    mode_cmd = b"$MODE,JSON\n" if json_only else b"$MODE,TEST\n"

    try:
        with serial.Serial(port, baudrate=baud, timeout=0.1) as ser:
            try:
                ser.reset_input_buffer()
                ser.write(mode_cmd)
                ser.flush()
            except Exception:  # noqa: BLE001
                pass
            last_mode_req = time.monotonic()
            with comm_lock:
                comm_ref.hw_label = port
                comm_ref.serial_connected = True
                comm_ref.serial_error = None
            try:
                while not stop_evt.is_set():
                    now_mono = time.monotonic()
                    if not json_only:
                        with comm_lock:
                            need_test_retry = not comm_ref.status_received and comm_ref.json_stream
                        if need_test_retry and (now_mono - last_mode_req) >= 0.5:
                            try:
                                ser.write(b"$MODE,TEST\n")
                                ser.flush()
                            except Exception:  # noqa: BLE001
                                pass
                            last_mode_req = now_mono

                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", errors="ignore").strip()
                    now_mono = time.monotonic()
                    parsed_status = parse_status_line(line)
                    if parsed_status is not None:
                        with comm_lock:
                            comm_ref.json_stream = False
                            update_comm_from_status(comm_ref, parsed_status, line, now_mono)
                        continue
                    pkt = parse_flow_line(line)
                    is_json_pkt = False
                    if pkt is None:
                        pkt = parse_json_line(line, acc=json_acc, now_mono=now_mono)
                        is_json_pkt = pkt is not None
                    if pkt is not None:
                        with comm_lock:
                            comm_ref.last_flow_mono = now_mono
                            comm_ref.json_stream = is_json_pkt
                        out_q.put(pkt)
                        if csv_writer is not None:
                            csv_writer.writerow(
                                [
                                    f"{pkt.t_s:.3f}", pkt.dx, pkt.dy, pkt.squal, pkt.shutter,
                                    pkt.tof_mm, pkt.tof_status, f"{pkt.z_fused_m:.3f}",
                                    f"{pkt.vx_mps:.3f}", f"{pkt.vy_mps:.3f}", f"{pkt.vz_mps:.3f}",
                                    f"{pkt.px_m:.3f}", f"{pkt.py_m:.3f}", pkt.quality_pct,
                                ]
                            )
            finally:
                if not json_only:
                    try:
                        ser.write(b"$MODE,JSON\n")
                        ser.flush()
                        time.sleep(0.02)
                    except Exception:  # noqa: BLE001
                        pass
    except Exception as exc:  # noqa: BLE001
        with comm_lock:
            comm_ref.serial_connected = False
            comm_ref.serial_error = str(exc)
    finally:
        if csv_file is not None:
            csv_file.close()


def demo_generator_worker(
    out_q: queue.Queue[FlowPacket],
    comm_ref: CommTelemetry,
    comm_lock: threading.Lock,
    stop_evt: threading.Event,
) -> None:
    """Synthetic 50 Hz LiteWing figure-8 hover stream for hardware-free verification."""
    rng = np.random.default_rng(42)
    with comm_lock:
        comm_ref.mode = "demo"
        comm_ref.hw_label = "DEMO MODE"
        comm_ref.pmw_ok = True
        comm_ref.tof_ok = True
        comm_ref.pmw_id = 0x49
        comm_ref.tof_id = 0xEACC
        comm_ref.pmw_age_ms = 10
        comm_ref.tof_age_ms = 20
        comm_ref.pmw_rx_hz = 100.0
        comm_ref.tof_rx_hz = 20.0
        comm_ref.status_received = True
    dt = 0.02
    t = 0.0
    fusion = PythonKalmanFusion()

    while not stop_evt.is_set():
        # Smooth figure-8 trajectory with gentle climb/descent
        z_true = 0.65 + 0.30 * math.sin(0.35 * t)
        vx_true = 0.45 * math.cos(0.55 * t)
        vy_true = 0.45 * math.cos(1.10 * t)

        # Convert true velocity back to quantized PMW3901 counts
        dx = int(round((vx_true * dt) / (RAD_PER_COUNT * z_true) + rng.normal(0.0, 0.8)))
        dy = int(round((vy_true * dt) / (RAD_PER_COUNT * z_true) + rng.normal(0.0, 0.8)))

        # Inject occasional ToF noise and rare outlier spike to showcase Kalman rejection
        tof_status = 0
        tof_mm = int(round(z_true * 1000.0 + rng.normal(0.0, 8.0)))
        if rng.random() < 0.02:
            tof_mm += int(rng.choice([-450, 650]))
        squal = int(np.clip(78 + rng.normal(0.0, 8.0), 35, 115))

        raw_pkt = FlowPacket(
            t_s=t, dx=dx, dy=dy, squal=squal, shutter=420,
            tof_mm=max(25, tof_mm), tof_status=tof_status,
            z_fused_m=0.0, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0,
            px_m=0.0, py_m=0.0, quality_pct=0,
        )
        fused_pkt = fusion.update(raw_pkt, dt)
        now_mono = time.monotonic()
        with comm_lock:
            comm_ref.last_flow_mono = now_mono
            comm_ref.last_status_mono = now_mono
        out_q.put(fused_pkt)

        t += dt
        time.sleep(dt)


def replay_csv_worker(
    csv_path: str,
    out_q: queue.Queue[FlowPacket],
    comm_ref: CommTelemetry,
    comm_lock: threading.Lock,
    stop_evt: threading.Event,
) -> None:
    """Replay a saved CSV file into the live plotter."""
    with comm_lock:
        comm_ref.mode = "replay"
        comm_ref.hw_label = csv_path
    with open(csv_path, "r", encoding="utf-8") as f:
        first_nonempty = ""
        for raw_line in f:
            stripped = raw_line.strip()
            if stripped:
                first_nonempty = stripped
                break
        f.seek(0)
        if first_nonempty.startswith("{"):
            acc = JsonStreamAccumulator()
            t_sim = 0.0
            for raw_line in f:
                if stop_evt.is_set():
                    break
                pkt = parse_json_line(raw_line, acc=acc, now_mono=t_sim)
                if pkt is None:
                    continue
                t_sim += 0.02
                time.sleep(0.02)
                with comm_lock:
                    comm_ref.last_flow_mono = time.monotonic()
                out_q.put(pkt)
            return

        reader = csv.DictReader(f)
        prev_t = None
        for row in reader:
            if stop_evt.is_set():
                break
            pkt = FlowPacket(
                t_s=float(row["t_s"]),
                dx=int(row["dx"]),
                dy=int(row["dy"]),
                squal=int(row["squal"]),
                shutter=int(row["shutter"]),
                tof_mm=int(row["tof_mm"]),
                tof_status=int(row["tof_status"]),
                z_fused_m=float(row["z_fused_m"]),
                vx_mps=float(row["vx_mps"]),
                vy_mps=float(row["vy_mps"]),
                vz_mps=float(row["vz_mps"]),
                px_m=float(row["px_m"]),
                py_m=float(row["py_m"]),
                quality_pct=int(row["quality_pct"]),
            )
            if prev_t is not None:
                delay = max(0.0, min(0.1, pkt.t_s - prev_t))
                time.sleep(delay)
            prev_t = pkt.t_s
            with comm_lock:
                comm_ref.last_flow_mono = time.monotonic()
            out_q.put(pkt)


def _sync_time_axis(
    ax: plt.Axes,
    t_arr: np.ndarray,
    y_min: float,
    y_max: float,
    *,
    symmetric: bool = False,
    min_half_span: float = 0.5,
) -> bool:
    """Update X/Y limits only when data approaches bounds, avoiding costly full redraws."""
    changed = False
    t0, t1 = float(t_arr[0]), float(t_arr[-1])
    t_span = max(4.0, t1 - t0)
    cur_x0, cur_x1 = ax.get_xlim()
    if cur_x1 <= cur_x0 or t1 > cur_x1 or t0 > cur_x0 + 0.25 * t_span or t1 < cur_x0:
        ax.set_xlim(t0, t0 + t_span * 1.20)
        changed = True

    cur_y0, cur_y1 = ax.get_ylim()
    if symmetric:
        peak = max(min_half_span, abs(y_min), abs(y_max))
        if cur_y1 <= cur_y0 or peak > cur_y1 * 0.92 or peak < cur_y1 * 0.35:
            lim = peak * 1.35
            ax.set_ylim(-lim, lim)
            changed = True
    else:
        top = max(min_half_span, y_max)
        if cur_y1 <= cur_y0 or top > cur_y1 * 0.92 or top < cur_y1 * 0.35 or cur_y0 != 0.0:
            ax.set_ylim(0.0, top * 1.35)
            changed = True
    return changed


def run_dashboard(args: argparse.Namespace) -> None:
    pkt_q: queue.Queue[FlowPacket] = queue.Queue()
    comm_ref = CommTelemetry()
    comm_lock = threading.Lock()
    stop_evt = threading.Event()

    if args.demo:
        comm_ref.mode = "demo"
        comm_ref.hw_label = "DEMO MODE"
        worker = threading.Thread(
            target=demo_generator_worker, args=(pkt_q, comm_ref, comm_lock, stop_evt), daemon=True
        )
    elif args.replay:
        comm_ref.mode = "replay"
        comm_ref.hw_label = args.replay
        worker = threading.Thread(
            target=replay_csv_worker, args=(args.replay, pkt_q, comm_ref, comm_lock, stop_evt), daemon=True
        )
    else:
        port = args.port or auto_detect_port()
        if not port:
            print(
                "Error: No serial port detected. Connect STM32 USB CDC or run with --demo.",
                file=sys.stderr,
            )
            sys.exit(2)
        comm_ref.mode = "serial"
        comm_ref.hw_label = port
        worker = threading.Thread(
            target=serial_reader_worker,
            args=(port, args.baud, pkt_q, comm_ref, comm_lock, stop_evt, args.csv, args.json),
            daemon=True,
        )
    worker.start()

    py_fusion = (
        PythonKalmanFusion(
            scale_x=args.scale_x,
            scale_y=args.scale_y,
            swap_xy=args.swap_xy,
            invert_x=args.invert_x,
            invert_y=args.invert_y,
        )
        if args.recompute
        else None
    )

    max_pts = args.window
    t_buf: deque[float] = deque(maxlen=max_pts)
    px_buf: deque[float] = deque(maxlen=max_pts)
    py_buf: deque[float] = deque(maxlen=max_pts)
    zf_buf: deque[float] = deque(maxlen=max_pts)
    zr_buf: deque[float] = deque(maxlen=max_pts)
    vx_buf: deque[float] = deque(maxlen=max_pts)
    vy_buf: deque[float] = deque(maxlen=max_pts)
    sp_buf: deque[float] = deque(maxlen=max_pts)
    dx_buf: deque[int] = deque(maxlen=max_pts)
    dy_buf: deque[int] = deque(maxlen=max_pts)
    sq_buf: deque[int] = deque(maxlen=max_pts)
    ql_buf: deque[int] = deque(maxlen=max_pts)

    plt.style.use("dark_background")
    fig = plt.figure(figsize=(14.0, 9.2))
    fig.canvas.manager.set_window_title("LiteWing PMW3901MB + VL53L1X Fused Telemetry")
    gs = fig.add_gridspec(
        3, 2,
        height_ratios=[0.45, 1.0, 1.0],
        top=0.92, bottom=0.06, left=0.06, right=0.96,
        hspace=0.34, wspace=0.25,
    )

    ax_comm = fig.add_subplot(gs[0, :])
    ax_traj = fig.add_subplot(gs[1, 0])
    ax_tof = fig.add_subplot(gs[1, 1])
    ax_vel = fig.add_subplot(gs[2, 0])
    ax_raw = fig.add_subplot(gs[2, 1])

    # 0. Sensor <-> MCU Communication Status section
    ax_comm.set_xlim(0.0, 1.0)
    ax_comm.set_ylim(0.0, 1.0)
    ax_comm.axis("off")
    ax_comm.text(
        0.004, 0.90, "SENSOR ↔ MCU COMMUNICATION STATUS",
        ha="left", va="center", fontsize=10, fontweight="bold", color="#80deea",
    )
    comm_overall_txt = ax_comm.text(
        0.996, 0.90, "Initializing link monitor...",
        ha="right", va="center", fontsize=9.2, fontweight="bold", family="monospace", color=COLOR_WARN,
        animated=True,
    )

    card_specs = [
        (0.004, "Optical Flow → MCU (PMW3901MB)"),
        (0.340, "ToF Ranging → MCU (VL53L1X)"),
        (0.676, "MCU → Host Link (STM32F411)"),
    ]
    card_widgets = []
    for x0, title in card_specs:
        box = FancyBboxPatch(
            (x0, 0.04), 0.320, 0.75,
            boxstyle="round,pad=0.0,rounding_size=0.015",
            facecolor="#121820", edgecolor="#37474f", linewidth=1.5,
            animated=True,
        )
        ax_comm.add_patch(box)
        ax_comm.text(
            x0 + 0.014, 0.62, title,
            ha="left", va="center", fontsize=9.2, fontweight="bold", color="#eceff1",
        )
        badge_txt = ax_comm.text(
            x0 + 0.306, 0.62, "● INIT",
            ha="right", va="center", fontsize=8.5, fontweight="bold", family="monospace", color=COLOR_WARN,
            bbox=dict(boxstyle="round,pad=0.22", facecolor="#1c2530", edgecolor=COLOR_WARN, linewidth=1.0),
            animated=True,
        )
        line1_txt = ax_comm.text(
            x0 + 0.014, 0.38, "--",
            ha="left", va="center", fontsize=8.3, family="monospace", color="#cfd8dc",
            animated=True,
        )
        line2_txt = ax_comm.text(
            x0 + 0.014, 0.17, "--",
            ha="left", va="center", fontsize=8.1, family="monospace", color="#b0bec5",
            animated=True,
        )
        card_widgets.append((box, badge_txt, line1_txt, line2_txt))

    # 1. Trajectory plot
    ax_traj.set_title("Fused 2D Trajectory (X vs Y, colored by Z)", fontsize=11, pad=8)
    ax_traj.set_xlabel("X Position (m)")
    ax_traj.set_ylabel("Y Position (m)")
    ax_traj.grid(True, alpha=0.25)
    ax_traj.set_aspect("equal", adjustable="box")
    ax_traj.set_xlim(-0.6, 0.6)
    ax_traj.set_ylim(-0.6, 0.6)
    traj_lc = LineCollection([], cmap="viridis", linewidth=2.2, animated=True)
    traj_lc.set_clim(0.0, 2.0)
    ax_traj.add_collection(traj_lc)
    cbar = fig.colorbar(traj_lc, ax=ax_traj, pad=0.02)
    cbar.set_label("Fused Z (m)")
    (curr_pt,) = ax_traj.plot([], [], "o", color="#ff5252", markersize=7, label="Current", animated=True)
    (start_pt,) = ax_traj.plot([0.0], [0.0], "x", color="#ffd740", markersize=8, label="Origin")
    vel_quiver = ax_traj.quiver([0.0], [0.0], [0.0], [0.0], color="#40c4ff", scale=2.5, width=0.008, animated=True)
    ax_traj.legend(loc="upper right", fontsize=8)

    # 2. ToF Altitude plot
    ax_tof.set_title("VL53L1X ToF Altitude: Raw vs Kalman Fused", fontsize=11, pad=8)
    ax_tof.set_xlabel("Time (s)")
    ax_tof.set_ylabel("Height Z (m)")
    ax_tof.grid(True, alpha=0.25)
    ax_tof.set_xlim(0.0, 10.0)
    ax_tof.set_ylim(0.0, 1.0)
    (line_z_raw,) = ax_tof.plot([], [], ".", color="#ffab40", alpha=0.45, markersize=3.5, label="ToF Raw (m)", animated=True)
    (line_z_fus,) = ax_tof.plot([], [], "-", color="#69f0ae", linewidth=2.0, label="Kalman Fused Z (m)", animated=True)
    ax_tof.legend(loc="upper right", fontsize=8)

    # 3. Fused Velocity plot
    ax_vel.set_title("Fused Metric Velocities", fontsize=11, pad=8)
    ax_vel.set_xlabel("Time (s)")
    ax_vel.set_ylabel("Velocity (m/s)")
    ax_vel.grid(True, alpha=0.25)
    ax_vel.set_xlim(0.0, 10.0)
    ax_vel.set_ylim(-0.5, 0.5)
    (line_vx,) = ax_vel.plot([], [], "-", color="#40c4ff", linewidth=1.6, label="Vx (m/s)", animated=True)
    (line_vy,) = ax_vel.plot([], [], "-", color="#ea80fc", linewidth=1.6, label="Vy (m/s)", animated=True)
    (line_sp,) = ax_vel.plot([], [], "--", color="#ffffff", alpha=0.75, linewidth=1.2, label="Speed (m/s)", animated=True)
    ax_vel.legend(loc="upper right", fontsize=8)

    # 4. Raw Flow & SQUAL plot
    ax_raw.set_title("PMW3901MB Raw Flow Counts & Surface Quality", fontsize=11, pad=8)
    ax_raw.set_xlabel("Time (s)")
    ax_raw.set_ylabel("Raw Counts (dX, dY)")
    ax_raw.grid(True, alpha=0.25)
    ax_raw.set_xlim(0.0, 10.0)
    ax_raw.set_ylim(-20.0, 20.0)
    (line_dx,) = ax_raw.plot([], [], "-", color="#4fc3f7", alpha=0.8, linewidth=1.2, label="dX (cnt)", animated=True)
    (line_dy,) = ax_raw.plot([], [], "-", color="#ffb74d", alpha=0.8, linewidth=1.2, label="dY (cnt)", animated=True)
    ax_qual = ax_raw.twinx()
    ax_qual.set_ylabel("SQUAL / Quality %")
    ax_qual.set_ylim(0, 140)
    (line_sq,) = ax_qual.plot([], [], ":", color="#b2ff59", linewidth=1.4, label="SQUAL", animated=True)
    (line_ql,) = ax_qual.plot([], [], "--", color="#ff5252", alpha=0.7, linewidth=1.2, label="Quality %", animated=True)
    ax_raw.legend(loc="upper left", fontsize=8)
    ax_qual.legend(loc="upper right", fontsize=8)

    hud_text = fig.text(
        0.5, 0.962, "Waiting for telemetry...", ha="center", va="center",
        fontsize=9.8, family="monospace", color="#e0f7fa", animated=True,
    )

    dynamic_comm_artists = [comm_overall_txt]
    for box, badge_txt, line1_txt, line2_txt in card_widgets:
        dynamic_comm_artists.extend([box, badge_txt, line1_txt, line2_txt])
    dynamic_plot_artists = [
        traj_lc, curr_pt, vel_quiver,
        line_z_raw, line_z_fus,
        line_vx, line_vy, line_sp,
        line_dx, line_dy, line_sq, line_ql,
    ]

    plot_axes = (ax_traj, ax_tof, ax_vel, ax_raw)
    state = {
        "last_t": None,
        "pkt_count": 0,
        "rate_hz": 0.0,
        "rate_t": time.monotonic(),
        "latest": None,
        "last_text_t": 0.0,
        "last_badge_sig": None,
    }
    bg_ref: dict[str, object] = {"fig": None, "plots": None, "busy": False}

    def on_resize(_event) -> None:
        bg_ref["fig"] = None
        bg_ref["plots"] = None

    def on_key(event) -> None:
        if event.key in ("r", "R"):
            for buf in (t_buf, px_buf, py_buf, zf_buf, zr_buf, vx_buf, vy_buf, sp_buf, dx_buf, dy_buf, sq_buf, ql_buf):
                buf.clear()
            if py_fusion is not None:
                py_fusion.px = 0.0
                py_fusion.py = 0.0
            bg_ref["fig"] = None
            bg_ref["plots"] = None

    fig.canvas.mpl_connect("resize_event", on_resize)
    fig.canvas.mpl_connect("key_press_event", on_key)

    def render_frame(axes_changed: bool, has_plots: bool, draw_text: bool) -> None:
        canvas = fig.canvas
        if bg_ref["fig"] is None or bg_ref["plots"] is None or axes_changed:
            canvas.draw()
            bg_ref["fig"] = canvas.copy_from_bbox(fig.bbox)
            bg_ref["plots"] = [(ax, canvas.copy_from_bbox(ax.bbox)) for ax in plot_axes]
            draw_text = True
        elif draw_text:
            canvas.restore_region(bg_ref["fig"])
        else:
            for _, ax_bg in bg_ref["plots"]:
                canvas.restore_region(ax_bg)

        if draw_text:
            fig.draw_artist(hud_text)
            for artist in dynamic_comm_artists:
                ax_comm.draw_artist(artist)
        if has_plots:
            for artist in dynamic_plot_artists:
                artist.axes.draw_artist(artist)

        if draw_text or not has_plots:
            canvas.blit(fig.bbox)
        else:
            for ax in plot_axes:
                canvas.blit(ax.bbox)

    def update() -> None:
        if bg_ref["busy"]:
            return
        bg_ref["busy"] = True
        try:
            while True:
                try:
                    pkt = pkt_q.get_nowait()
                except queue.Empty:
                    break
                if py_fusion is not None:
                    dt = (pkt.t_s - state["last_t"]) if state["last_t"] is not None else 0.02
                    pkt = py_fusion.update(pkt, dt)
                state["last_t"] = pkt.t_s
                state["latest"] = pkt
                state["pkt_count"] += 1

                t_buf.append(pkt.t_s)
                px_buf.append(pkt.px_m)
                py_buf.append(pkt.py_m)
                zf_buf.append(pkt.z_fused_m)
                zr_buf.append(pkt.tof_mm * 0.001)
                vx_buf.append(pkt.vx_mps)
                vy_buf.append(pkt.vy_mps)
                sp_buf.append(math.hypot(pkt.vx_mps, pkt.vy_mps))
                dx_buf.append(pkt.dx)
                dy_buf.append(pkt.dy)
                sq_buf.append(pkt.squal)
                ql_buf.append(pkt.quality_pct)

            now = time.monotonic()
            if (now - state["rate_t"]) >= 0.5:
                state["rate_hz"] = state["pkt_count"] / (now - state["rate_t"])
                state["pkt_count"] = 0
                state["rate_t"] = now

            with comm_lock:
                comm_snap = replace(comm_ref)

            pmw_card, tof_card, link_card, overall = evaluate_comm_cards(
                comm_snap, state["latest"], state["rate_hz"], now
            )
            badge_sig = (
                pmw_card.badge, tof_card.badge, link_card.badge, overall[0]
            )
            draw_text = (
                badge_sig != state["last_badge_sig"]
                or (now - state["last_text_t"]) >= 0.20
                or bg_ref["fig"] is None
            )
            if draw_text:
                state["last_badge_sig"] = badge_sig
                state["last_text_t"] = now
                for (box, badge_txt, line1_txt, line2_txt), card in zip(
                    card_widgets, (pmw_card, tof_card, link_card)
                ):
                    box.set_edgecolor(card.color)
                    badge_txt.set_text(f"● {card.badge}")
                    badge_txt.set_color(card.color)
                    badge_patch = badge_txt.get_bbox_patch()
                    if badge_patch is not None:
                        badge_patch.set_edgecolor(card.color)
                    line1_txt.set_text(card.line1)
                    line2_txt.set_text(card.line2)

                comm_overall_txt.set_text(overall[0])
                comm_overall_txt.set_color(overall[1])

            if len(t_buf) < 2:
                if draw_text:
                    hud_text.set_text(
                        f"{comm_snap.hw_label} | Waiting for $FLOW frames... (Press R to clear)"
                    )
                    render_frame(axes_changed=False, has_plots=False, draw_text=True)
                return

            t_arr = np.asarray(t_buf)
            px_arr = np.asarray(px_buf)
            py_arr = np.asarray(py_buf)
            zf_arr = np.asarray(zf_buf)

            # Trajectory LineCollection colored by height
            pts = np.column_stack([px_arr, py_arr]).reshape(-1, 1, 2)
            segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
            traj_lc.set_segments(segs)
            traj_lc.set_array(zf_arr[:-1])
            z_max = max(1.2, float(np.max(zf_arr)) * 1.1)
            traj_lc.set_clim(0.0, z_max)

            curr_pt.set_data([px_arr[-1]], [py_arr[-1]])
            vel_quiver.set_offsets([[px_arr[-1], py_arr[-1]]])
            vel_quiver.set_UVC([vx_buf[-1]], [vy_buf[-1]])

            axes_changed = False
            px_min, px_max = float(np.min(px_arr)), float(np.max(px_arr))
            py_min, py_max = float(np.min(py_arr)), float(np.max(py_arr))
            cur_tx0, cur_tx1 = ax_traj.get_xlim()
            cur_ty0, cur_ty1 = ax_traj.get_ylim()
            if px_min < cur_tx0 or px_max > cur_tx1 or py_min < cur_ty0 or py_max > cur_ty1:
                cx = 0.5 * (px_min + px_max)
                cy = 0.5 * (py_min + py_max)
                half = 0.5 * max(0.8, px_max - px_min, py_max - py_min) * 1.45
                ax_traj.set_xlim(cx - half, cx + half)
                ax_traj.set_ylim(cy - half, cy + half)
                axes_changed = True

            # Time-series plots (only re-draw full axes when limits need expanding/scrolling)
            line_z_raw.set_data(t_arr, zr_buf)
            line_z_fus.set_data(t_arr, zf_arr)
            axes_changed |= _sync_time_axis(ax_tof, t_arr, 0.0, float(np.max(zf_arr)), min_half_span=0.5)

            line_vx.set_data(t_arr, vx_buf)
            line_vy.set_data(t_arr, vy_buf)
            line_sp.set_data(t_arr, sp_buf)
            v_peak = float(np.max(np.abs(sp_buf)))
            axes_changed |= _sync_time_axis(ax_vel, t_arr, -v_peak, v_peak, symmetric=True, min_half_span=0.4)

            line_dx.set_data(t_arr, dx_buf)
            line_dy.set_data(t_arr, dy_buf)
            c_peak = float(max(np.max(np.abs(dx_buf)), np.max(np.abs(dy_buf))))
            axes_changed |= _sync_time_axis(ax_raw, t_arr, -c_peak, c_peak, symmetric=True, min_half_span=15.0)
            line_sq.set_data(t_arr, sq_buf)
            line_ql.set_data(t_arr, ql_buf)

            if draw_text or axes_changed:
                lp = state["latest"]
                st_lbl = TOF_STATUS_LABELS.get(lp.tof_status, str(lp.tof_status))
                hud_text.set_text(
                    f"{comm_snap.hw_label} | {state['rate_hz']:.1f} Hz | "
                    f"Pos: ({lp.px_m:+.2f}, {lp.py_m:+.2f}) m | "
                    f"Z: {lp.z_fused_m:.2f} m (ToF {lp.tof_mm}mm st={lp.tof_status}:{st_lbl}) | "
                    f"V: ({lp.vx_mps:+.2f}, {lp.vy_mps:+.2f}) m/s | SQUAL={lp.squal} Q={lp.quality_pct}%"
                )
            render_frame(axes_changed=axes_changed, has_plots=True, draw_text=draw_text)
        finally:
            bg_ref["busy"] = False

    fig._dashboard_update = update  # type: ignore[attr-defined]
    timer = fig.canvas.new_timer(interval=50)
    timer.add_callback(update)
    timer.start()
    try:
        plt.show()
    finally:
        timer.stop()
        stop_evt.set()
        worker.join(timeout=1.0)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="LiteWing PMW3901MB + VL53L1X ToF Fusion & Live Graph Visualizer"
    )
    parser.add_argument("--port", help="Serial COM port (e.g. COM5). Auto-detects STM32 CDC if omitted.")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200).")
    parser.add_argument("--csv", help="Optional CSV file path to log received telemetry.")
    parser.add_argument("--replay", help="Replay a previously logged CSV file.")
    parser.add_argument("--demo", action="store_true", help="Run synthetic flight simulation without hardware.")
    parser.add_argument("--json", action="store_true", help="Keep STM32 in compact NDJSON {t,fx,fy,h} mode instead of entering test mode.")
    parser.add_argument("--window", type=int, default=500, help="Sliding plot window in samples (default: 500).")
    parser.add_argument("--recompute", action="store_true", help="Re-run Kalman fusion in Python on raw values.")
    parser.add_argument("--scale-x", type=float, default=1.0, help="Python fusion X scale factor.")
    parser.add_argument("--scale-y", type=float, default=1.0, help="Python fusion Y scale factor.")
    parser.add_argument("--swap-xy", action="store_true", help="Swap X/Y axes in Python fusion.")
    parser.add_argument("--invert-x", action="store_true", help="Invert X axis in Python fusion.")
    parser.add_argument("--invert-y", action="store_true", help="Invert Y axis in Python fusion.")
    args = parser.parse_args()
    run_dashboard(args)


if __name__ == "__main__":
    main()
