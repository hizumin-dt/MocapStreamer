#!/usr/bin/env python3
"""
Unified Motion-to-Keyboard/Mouse Mapping Engine for MocapStreamer.

Combines:
- iPhone MocapStreamer UDP packets (default port 9000): face orientation & green LED / hand position
- XIAO nRF52840 Sense data gloves via BLE-to-UDP bridge (default port 9001):
  calibrated 5 fingers + onboard IMU accel/gyro + shot event (left & right hands)

Supports user-defined:
- Action rules: arbitrary AND combinations of sensor conditions -> keyboard keys,
  mouse buttons, or scroll wheel (hold / tap modes with hysteresis & suppression)
- Axis rules: continuous sensor channels -> relative mouse movement (REL_X / REL_Y)
  or scroll wheel (REL_WHEEL) with deadzone, curve, sensitivity, inversion, and gating conditions

Outputs via either:
- DryRunInputBackend (safe default; records live state & event log for UI preview)
- UInputMouseKeyboardBackend (Linux /dev/uinput separate virtual keyboard & mouse devices;
  works natively on Arch Linux / KDE Plasma Wayland)
"""

from __future__ import annotations

import json
import math
import socket
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional, Protocol

from mocap_receiver import MotionFrame


# ---------------------------------------------------------------------------
# Sensor Channel Catalog
# ---------------------------------------------------------------------------

CHANNEL_SPECS: tuple[dict[str, Any], ...] = (
    # Face (iPhone UDP 9000)
    {"id": "face.detected", "label": "顔 検出", "category": "face", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "face.yaw", "label": "顔 左右 (Yaw)", "category": "face", "unit": "deg", "min": -60.0, "max": 60.0, "step": 1.0, "default_threshold": 15.0, "default_hysteresis": 3.0},
    {"id": "face.pitch", "label": "顔 上下 (Pitch)", "category": "face", "unit": "deg", "min": -45.0, "max": 45.0, "step": 1.0, "default_threshold": 12.0, "default_hysteresis": 2.5},
    {"id": "face.roll", "label": "顔 傾き (Roll)", "category": "face", "unit": "deg", "min": -45.0, "max": 45.0, "step": 1.0, "default_threshold": 15.0, "default_hysteresis": 3.0},
    {"id": "face.x", "label": "顔 画面X", "category": "face", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.65, "default_hysteresis": 0.05},
    {"id": "face.y", "label": "顔 画面Y", "category": "face", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.65, "default_hysteresis": 0.05},
    {"id": "face.size", "label": "顔 大きさ(近さ)", "category": "face", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.35, "default_hysteresis": 0.04},
    # Green LED / camera hand (iPhone UDP 9000)
    {"id": "led.present", "label": "緑LED 検出", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "led.x", "label": "緑LED 位置X", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.65, "default_hysteresis": 0.05},
    {"id": "led.y", "label": "緑LED 位置Y", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.35, "default_hysteresis": 0.05},
    {"id": "led.size", "label": "緑LED 大きさ(距離Z)", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.01, "default_threshold": 0.12, "default_hysteresis": 0.02},
    {"id": "led.both_present", "label": "両手LED 同時検出", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "led.distance", "label": "両手LEDの距離 (近いほど小)", "category": "led", "unit": "", "min": 0.0, "max": 1.42, "step": 0.02, "default_threshold": 0.18, "default_hysteresis": 0.04},
    {"id": "led.dx", "label": "両手LED X差 (上下並び)", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.01, "default_threshold": 0.08, "default_hysteresis": 0.03},
    {"id": "led.dy", "label": "両手LED Y差 (左右並び)", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.01, "default_threshold": 0.15, "default_hysteresis": 0.03},
    {"id": "led.right.present", "label": "右手LED 検出", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "led.right.x", "label": "右手LED 位置X", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.70, "default_hysteresis": 0.05},
    {"id": "led.right.y", "label": "右手LED 位置Y", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.35, "default_hysteresis": 0.05},
    {"id": "led.right.size", "label": "右手LED 大きさ", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.01, "default_threshold": 0.12, "default_hysteresis": 0.02},
    {"id": "led.left.present", "label": "左手LED 検出", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "led.left.x", "label": "左手LED 位置X", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.30, "default_hysteresis": 0.05},
    {"id": "led.left.y", "label": "左手LED 位置Y", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.02, "default_threshold": 0.35, "default_hysteresis": 0.05},
    {"id": "led.left.size", "label": "左手LED 大きさ", "category": "led", "unit": "", "min": 0.0, "max": 1.0, "step": 0.01, "default_threshold": 0.12, "default_hysteresis": 0.02},
    # Right Glove (UDP 9001)
    {"id": "glove.right.connected", "label": "右手 接続", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "glove.right.thumb", "label": "右手 親指", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.right.index", "label": "右手 人差し指", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.right.middle", "label": "右手 中指", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.right.ring", "label": "右手 薬指", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.right.pinky", "label": "右手 小指", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.right.fist", "label": "右手 握り度 (平均)", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.right.open", "label": "右手 開き度", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.right.shot", "label": "右手 射撃トリガー", "category": "glove_right", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "glove.right.ax", "label": "右手 加速度X", "category": "glove_right", "unit": "g", "min": -4.0, "max": 4.0, "step": 0.1, "default_threshold": 0.8, "default_hysteresis": 0.15},
    {"id": "glove.right.ay", "label": "右手 加速度Y", "category": "glove_right", "unit": "g", "min": -4.0, "max": 4.0, "step": 0.1, "default_threshold": 0.8, "default_hysteresis": 0.15},
    {"id": "glove.right.az", "label": "右手 加速度Z", "category": "glove_right", "unit": "g", "min": -4.0, "max": 4.0, "step": 0.1, "default_threshold": 0.8, "default_hysteresis": 0.15},
    {"id": "glove.right.accel_mag", "label": "右手 振り強度 (合成G)", "category": "glove_right", "unit": "g", "min": 0.0, "max": 6.0, "step": 0.1, "default_threshold": 2.0, "default_hysteresis": 0.3},
    {"id": "glove.right.gx", "label": "右手 ジャイロX", "category": "glove_right", "unit": "deg/s", "min": -400.0, "max": 400.0, "step": 10.0, "default_threshold": 80.0, "default_hysteresis": 15.0},
    {"id": "glove.right.gy", "label": "右手 ジャイロY", "category": "glove_right", "unit": "deg/s", "min": -400.0, "max": 400.0, "step": 10.0, "default_threshold": 80.0, "default_hysteresis": 15.0},
    {"id": "glove.right.gz", "label": "右手 ジャイロZ", "category": "glove_right", "unit": "deg/s", "min": -400.0, "max": 400.0, "step": 10.0, "default_threshold": 80.0, "default_hysteresis": 15.0},
    {"id": "glove.right.gyro_mag", "label": "右手 回転速度 (合成)", "category": "glove_right", "unit": "deg/s", "min": 0.0, "max": 600.0, "step": 10.0, "default_threshold": 150.0, "default_hysteresis": 25.0},
    # Left Glove (UDP 9001)
    {"id": "glove.left.connected", "label": "左手 接続", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "glove.left.thumb", "label": "左手 親指", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.left.index", "label": "左手 人差し指", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.left.middle", "label": "左手 中指", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.left.ring", "label": "左手 薬指", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.left.pinky", "label": "左手 小指", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.left.fist", "label": "左手 握り度 (平均)", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.left.open", "label": "左手 開き度", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 0.05, "default_threshold": 0.70, "default_hysteresis": 0.12},
    {"id": "glove.left.shot", "label": "左手 射撃トリガー", "category": "glove_left", "unit": "", "min": 0.0, "max": 1.0, "step": 1.0, "default_threshold": 0.5, "default_hysteresis": 0.0},
    {"id": "glove.left.ax", "label": "左手 加速度X", "category": "glove_left", "unit": "g", "min": -4.0, "max": 4.0, "step": 0.1, "default_threshold": 0.8, "default_hysteresis": 0.15},
    {"id": "glove.left.ay", "label": "左手 加速度Y", "category": "glove_left", "unit": "g", "min": -4.0, "max": 4.0, "step": 0.1, "default_threshold": 0.8, "default_hysteresis": 0.15},
    {"id": "glove.left.az", "label": "左手 加速度Z", "category": "glove_left", "unit": "g", "min": -4.0, "max": 4.0, "step": 0.1, "default_threshold": 0.8, "default_hysteresis": 0.15},
    {"id": "glove.left.accel_mag", "label": "左手 振り強度 (合成G)", "category": "glove_left", "unit": "g", "min": 0.0, "max": 6.0, "step": 0.1, "default_threshold": 2.0, "default_hysteresis": 0.3},
    {"id": "glove.left.gx", "label": "左手 ジャイロX", "category": "glove_left", "unit": "deg/s", "min": -400.0, "max": 400.0, "step": 10.0, "default_threshold": 80.0, "default_hysteresis": 15.0},
    {"id": "glove.left.gy", "label": "左手 ジャイロY", "category": "glove_left", "unit": "deg/s", "min": -400.0, "max": 400.0, "step": 10.0, "default_threshold": 80.0, "default_hysteresis": 15.0},
    {"id": "glove.left.gz", "label": "左手 ジャイロZ", "category": "glove_left", "unit": "deg/s", "min": -400.0, "max": 400.0, "step": 10.0, "default_threshold": 80.0, "default_hysteresis": 15.0},
    {"id": "glove.left.gyro_mag", "label": "左手 回転速度 (合成)", "category": "glove_left", "unit": "deg/s", "min": 0.0, "max": 600.0, "step": 10.0, "default_threshold": 150.0, "default_hysteresis": 25.0},
)

CHANNEL_SPEC_MAP: dict[str, dict[str, Any]] = {spec["id"]: spec for spec in CHANNEL_SPECS}

MOUSE_BUTTON_OUTPUTS: tuple[str, ...] = (
    "mouse_left",
    "mouse_right",
    "mouse_middle",
    "mouse_side",
    "mouse_extra",
)

WHEEL_OUTPUTS: tuple[str, ...] = ("wheel_up", "wheel_down")

KEYBOARD_SPECIAL_OUTPUTS: tuple[str, ...] = (
    "space",
    "enter",
    "esc",
    "tab",
    "shift",
    "lshift",
    "rshift",
    "ctrl",
    "lctrl",
    "rctrl",
    "alt",
    "lalt",
    "ralt",
    "up",
    "down",
    "left",
    "right",
    "backspace",
    "delete",
    "home",
    "end",
    "pageup",
    "pagedown",
)

ALL_OUTPUT_NAMES: tuple[str, ...] = (
    MOUSE_BUTTON_OUTPUTS
    + WHEEL_OUTPUTS
    + KEYBOARD_SPECIAL_OUTPUTS
    + tuple("abcdefghijklmnopqrstuvwxyz")
    + tuple("0123456789")
    + tuple(f"f{i}" for i in range(1, 13))
)

VALID_OPS: frozenset[str] = frozenset({">=", "<=", "between", "outside"})
VALID_AXIS_TARGETS: frozenset[str] = frozenset({"mouse_x", "mouse_y", "mouse_wheel"})
VALID_AXIS_MODES: frozenset[str] = frozenset({"rate", "relative", "hybrid"})


# ---------------------------------------------------------------------------
# Glove Data Model & UDP Receiver (Port 9001)
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class GloveFrame:
    side: str
    seq: int
    thumb: float
    index: float
    middle: float
    ring: float
    pinky: float
    imu_ok: bool
    ax: float
    ay: float
    az: float
    accel_mag: float
    gx: float
    gy: float
    gz: float
    gyro_mag: float
    shot: bool
    motor: int
    received_at: float

    @classmethod
    def from_dict(cls, obj: dict[str, Any], received_at: Optional[float] = None) -> "GloveFrame":
        fingers = obj.get("fingers") or {}
        imu = obj.get("imu") or {}
        ax = float(imu.get("ax", 0.0))
        ay = float(imu.get("ay", 0.0))
        az = float(imu.get("az", 0.0))
        gx = float(imu.get("gx", 0.0))
        gy = float(imu.get("gy", 0.0))
        gz = float(imu.get("gz", 0.0))
        accel_mag = float(imu.get("accel_mag", math.sqrt(ax * ax + ay * ay + az * az)))
        gyro_mag = float(imu.get("gyro_mag", math.sqrt(gx * gx + gy * gy + gz * gz)))
        side_raw = str(obj.get("side", "right")).lower()
        side = "left" if side_raw == "left" else "right"
        return cls(
            side=side,
            seq=int(obj.get("seq", 0)),
            thumb=float(fingers.get("thumb", 0.0)),
            index=float(fingers.get("index", 0.0)),
            middle=float(fingers.get("middle", 0.0)),
            ring=float(fingers.get("ring", 0.0)),
            pinky=float(fingers.get("pinky", 0.0)),
            imu_ok=bool(imu.get("ok", False)),
            ax=ax,
            ay=ay,
            az=az,
            accel_mag=accel_mag,
            gx=gx,
            gy=gy,
            gz=gz,
            gyro_mag=gyro_mag,
            shot=bool(obj.get("shot", False)),
            motor=int(obj.get("motor", 0)),
            received_at=time.monotonic() if received_at is None else received_at,
        )


class GloveUdpReceiver:
    """Background UDP JSON receiver for left/right BLE glove bridge packets."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 9001,
        on_frame: Optional[Callable[[GloveFrame], None]] = None,
    ) -> None:
        self.host = host
        self.port = port
        self.on_frame = on_frame

        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frames: dict[str, GloveFrame] = {}
        self._shot_until: dict[str, float] = {"right": 0.0, "left": 0.0}
        self._packet_count = 0
        self._hz_window_start: dict[str, float] = {"right": 0.0, "left": 0.0}
        self._hz_window_count: dict[str, int] = {"right": 0, "left": 0}
        self._receive_hz: dict[str, float] = {"right": 0.0, "left": 0.0}

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
        except OSError:
            pass
        self._sock.bind((self.host, self.port))
        self._sock.settimeout(0.25)
        self._thread = threading.Thread(target=self._run, name="GloveUdpReceiver", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def _run(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                raw, _addr = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break

            # Drain any queued UDP packets so we always process the latest state with minimal latency.
            batch = [raw]
            self._sock.setblocking(False)
            try:
                for _ in range(32):
                    try:
                        more, _ = self._sock.recvfrom(4096)
                        batch.append(more)
                    except BlockingIOError:
                        break
                    except OSError:
                        break
            finally:
                try:
                    self._sock.settimeout(0.25)
                except OSError:
                    pass

            last_frame: Optional[GloveFrame] = None
            now = time.monotonic()
            for item in batch:
                try:
                    obj = json.loads(item.decode("utf-8"))
                except Exception:
                    continue
                frame = self.ingest_dict(obj, now=now, notify=False)
                if frame is not None:
                    last_frame = frame

            if last_frame is not None and self.on_frame is not None:
                try:
                    self.on_frame(last_frame)
                except Exception:
                    pass

    def ingest_dict(
        self,
        obj: dict[str, Any],
        now: Optional[float] = None,
        notify: bool = True,
    ) -> Optional[GloveFrame]:
        """Ingest a decoded glove packet dict (from UDP or embedded BLE)."""
        ts = time.monotonic() if now is None else now
        try:
            frame = GloveFrame.from_dict(obj, received_at=ts)
        except Exception:
            return None

        with self._lock:
            self._frames[frame.side] = frame
            if frame.shot:
                self._shot_until[frame.side] = ts + 0.12
            self._packet_count += 1
            start = self._hz_window_start[frame.side]
            if start <= 0.0:
                self._hz_window_start[frame.side] = ts
                self._hz_window_count[frame.side] = 1
            else:
                self._hz_window_count[frame.side] += 1
                elapsed = ts - start
                if elapsed >= 0.5:
                    self._receive_hz[frame.side] = self._hz_window_count[frame.side] / elapsed
                    self._hz_window_start[frame.side] = ts
                    self._hz_window_count[frame.side] = 0

        if notify and self.on_frame is not None:
            try:
                self.on_frame(frame)
            except Exception:
                pass
        return frame

    def receive_hz(self, side: str, max_age_sec: float = 0.5, now: Optional[float] = None) -> float:
        ts = time.monotonic() if now is None else now
        with self._lock:
            frame = self._frames.get(side)
            if frame is None or (ts - frame.received_at) > max_age_sec:
                return 0.0
            return self._receive_hz.get(side, 0.0)

    def latest(
        self,
        side: str,
        max_age_sec: Optional[float] = 0.5,
        now: Optional[float] = None,
    ) -> tuple[Optional[GloveFrame], bool]:
        """Return (latest_frame_or_None, shot_latched)."""
        ts = time.monotonic() if now is None else now
        with self._lock:
            frame = self._frames.get(side)
            shot_latched = ts <= self._shot_until.get(side, 0.0)
        if frame is None:
            return None, False
        if max_age_sec is not None and (ts - frame.received_at) > max_age_sec:
            return None, False
        return frame, shot_latched

    @property
    def packet_count(self) -> int:
        with self._lock:
            return self._packet_count


# ---------------------------------------------------------------------------
# Unified Sensor Snapshot
# ---------------------------------------------------------------------------


@dataclass
class SensorSnapshot:
    """Flat channel view built from iPhone MotionFrame + left/right GloveFrames."""

    values: dict[str, float]
    face_ok: bool = False
    led_ok: bool = False
    led_left_ok: bool = False
    led_right_ok: bool = False
    glove_right_ok: bool = False
    glove_left_ok: bool = False
    iphone_fps: float = 0.0

    def is_channel_available(self, channel: str) -> bool:
        if channel in (
            "face.detected",
            "led.present",
            "led.both_present",
            "led.left.present",
            "led.right.present",
            "glove.right.connected",
            "glove.left.connected",
        ):
            return True
        if channel in ("led.distance", "led.dx", "led.dy"):
            return self.led_left_ok and self.led_right_ok
        if channel.startswith("led.left."):
            return self.led_left_ok
        if channel.startswith("led.right."):
            return self.led_right_ok
        if channel.startswith("face."):
            return self.face_ok
        if channel.startswith("led."):
            return self.led_ok
        if channel.startswith("glove.right."):
            return self.glove_right_ok
        if channel.startswith("glove.left."):
            return self.glove_left_ok
        return channel in self.values


def build_snapshot(
    motion_frame: Optional[MotionFrame] = None,
    glove_right: Optional[GloveFrame] = None,
    glove_left: Optional[GloveFrame] = None,
    right_shot_latched: bool = False,
    left_shot_latched: bool = False,
    overrides: Optional[dict[str, float]] = None,
) -> SensorSnapshot:
    """Assemble a SensorSnapshot from latest live frames (plus optional test overrides)."""
    vals: dict[str, float] = {spec["id"]: 0.0 for spec in CHANNEL_SPECS}
    vals["face.x"] = 0.5
    vals["face.y"] = 0.5
    vals["led.x"] = 0.5
    vals["led.y"] = 0.5
    vals["led.left.x"] = 0.5
    vals["led.left.y"] = 0.5
    vals["led.right.x"] = 0.5
    vals["led.right.y"] = 0.5
    vals["led.distance"] = 1.42
    vals["led.dx"] = 1.0
    vals["led.dy"] = 1.0

    face_ok = False
    led_ok = False
    led_left_ok = False
    led_right_ok = False
    iphone_fps = 0.0

    if motion_frame is not None:
        iphone_fps = float(motion_frame.camera_fps)
        f = motion_frame.face
        face_ok = bool(f.detected)
        vals["face.detected"] = 1.0 if face_ok else 0.0
        if face_ok:
            vals["face.yaw"] = float(f.yaw)
            vals["face.pitch"] = float(f.pitch)
            vals["face.roll"] = float(f.roll)
            vals["face.x"] = float(f.x)
            vals["face.y"] = float(f.y)
            vals["face.size"] = float(f.size)

        led_left = motion_frame.hand("led_left")
        led_right = motion_frame.hand("led_right")
        if led_left is None and led_right is None and len(motion_frame.hands) >= 2:
            # Also works cleanly if 2 hands come from Vision AI mode
            sorted_hands = sorted(motion_frame.hands[:2], key=lambda h: h.x)
            led_left, led_right = sorted_hands[0], sorted_hands[1]

        if led_left is not None:
            led_left_ok = True
            vals["led.left.present"] = 1.0
            vals["led.left.x"] = float(led_left.x)
            vals["led.left.y"] = float(led_left.y)
            vals["led.left.size"] = float(led_left.size)

        if led_right is not None:
            led_right_ok = True
            vals["led.right.present"] = 1.0
            vals["led.right.x"] = float(led_right.x)
            vals["led.right.y"] = float(led_right.y)
            vals["led.right.size"] = float(led_right.size)

        if led_left_ok and led_right_ok:
            dx_val = abs(vals["led.right.x"] - vals["led.left.x"])
            dy_val = abs(vals["led.right.y"] - vals["led.left.y"])
            vals["led.both_present"] = 1.0
            vals["led.dx"] = round(dx_val, 3)
            vals["led.dy"] = round(dy_val, 3)
            vals["led.distance"] = round(math.hypot(dx_val, dy_val), 3)

        led_hand = motion_frame.hand("led_green") or led_right
        if led_hand is None and motion_frame.hands:
            led_hand = motion_frame.hands[0]
        if led_hand is not None:
            led_ok = True
            vals["led.present"] = 1.0
            vals["led.x"] = float(led_hand.x)
            vals["led.y"] = float(led_hand.y)
            vals["led.size"] = float(led_hand.size)

    glove_right_ok = glove_right is not None
    if glove_right is not None:
        _populate_glove_channels(vals, "right", glove_right, right_shot_latched)

    glove_left_ok = glove_left is not None
    if glove_left is not None:
        _populate_glove_channels(vals, "left", glove_left, left_shot_latched)

    # Optional manual overrides (for Web UI live simulator & automated tests)
    if overrides:
        for ch, raw_v in overrides.items():
            v = float(raw_v)
            vals[ch] = v
            if ch.startswith("face.") and ch != "face.detected":
                face_ok = True
                vals["face.detected"] = 1.0
            elif ch == "face.detected":
                face_ok = v >= 0.5
            elif ch in ("led.distance", "led.dx", "led.dy"):
                led_ok = True
                led_left_ok = True
                led_right_ok = True
                vals["led.present"] = 1.0
                vals["led.both_present"] = 1.0
                vals["led.left.present"] = 1.0
                vals["led.right.present"] = 1.0
            elif ch.startswith("led.left."):
                if ch == "led.left.present":
                    led_left_ok = v >= 0.5
                else:
                    led_left_ok = True
                    vals["led.left.present"] = 1.0
                led_ok = led_ok or led_left_ok
                if led_ok:
                    vals["led.present"] = 1.0
            elif ch.startswith("led.right."):
                if ch == "led.right.present":
                    led_right_ok = v >= 0.5
                else:
                    led_right_ok = True
                    vals["led.right.present"] = 1.0
                led_ok = led_ok or led_right_ok
                if led_ok:
                    vals["led.present"] = 1.0
            elif ch == "led.both_present":
                both = v >= 0.5
                led_left_ok = both
                led_right_ok = both
                led_ok = led_ok or both
            elif ch.startswith("led.") and ch != "led.present":
                led_ok = True
                vals["led.present"] = 1.0
            elif ch == "led.present":
                led_ok = v >= 0.5
            elif ch.startswith("glove.right.") and ch != "glove.right.connected":
                glove_right_ok = True
                vals["glove.right.connected"] = 1.0
            elif ch == "glove.right.connected":
                glove_right_ok = v >= 0.5
            elif ch.startswith("glove.left.") and ch != "glove.left.connected":
                glove_left_ok = True
                vals["glove.left.connected"] = 1.0
            elif ch == "glove.left.connected":
                glove_left_ok = v >= 0.5

        if (
            led_left_ok
            and led_right_ok
            and any(k.startswith("led.left.") or k.startswith("led.right.") for k in overrides)
        ):
            vals["led.both_present"] = 1.0
            dx_val = abs(vals["led.right.x"] - vals["led.left.x"])
            dy_val = abs(vals["led.right.y"] - vals["led.left.y"])
            if "led.dx" not in overrides:
                vals["led.dx"] = round(dx_val, 3)
            if "led.dy" not in overrides:
                vals["led.dy"] = round(dy_val, 3)
            if "led.distance" not in overrides:
                vals["led.distance"] = round(math.hypot(dx_val, dy_val), 3)

        # Recompute derived fist/open if individual fingers were overridden
        for side in ("right", "left"):
            if any(f"glove.{side}.{fn}" in overrides for fn in ("thumb", "index", "middle", "ring", "pinky")):
                avg = sum(vals[f"glove.{side}.{fn}"] for fn in ("thumb", "index", "middle", "ring", "pinky")) / 5.0
                if f"glove.{side}.fist" not in overrides:
                    vals[f"glove.{side}.fist"] = round(avg, 3)
                if f"glove.{side}.open" not in overrides:
                    vals[f"glove.{side}.open"] = round(max(0.0, 1.0 - avg), 3)

    return SensorSnapshot(
        values=vals,
        face_ok=face_ok,
        led_ok=led_ok,
        led_left_ok=led_left_ok,
        led_right_ok=led_right_ok,
        glove_right_ok=glove_right_ok,
        glove_left_ok=glove_left_ok,
        iphone_fps=iphone_fps,
    )


def _populate_glove_channels(
    vals: dict[str, float], side: str, g: GloveFrame, shot_latched: bool
) -> None:
    prefix = f"glove.{side}."
    vals[prefix + "connected"] = 1.0
    vals[prefix + "thumb"] = g.thumb
    vals[prefix + "index"] = g.index
    vals[prefix + "middle"] = g.middle
    vals[prefix + "ring"] = g.ring
    vals[prefix + "pinky"] = g.pinky
    fist = (g.thumb + g.index + g.middle + g.ring + g.pinky) / 5.0
    vals[prefix + "fist"] = round(fist, 3)
    vals[prefix + "open"] = round(max(0.0, 1.0 - fist), 3)
    vals[prefix + "shot"] = 1.0 if (g.shot or shot_latched) else 0.0
    vals[prefix + "ax"] = g.ax
    vals[prefix + "ay"] = g.ay
    vals[prefix + "az"] = g.az
    vals[prefix + "accel_mag"] = g.accel_mag
    vals[prefix + "gx"] = g.gx
    vals[prefix + "gy"] = g.gy
    vals[prefix + "gz"] = g.gz
    vals[prefix + "gyro_mag"] = g.gyro_mag


# ---------------------------------------------------------------------------
# Output Backends (Keyboard + Mouse + Wheel)
# ---------------------------------------------------------------------------


class InputBackend(Protocol):
    def press(self, code: str) -> None: ...
    def release(self, code: str) -> None: ...
    def move_mouse(self, dx: int, dy: int) -> None: ...
    def scroll_wheel(self, delta: int) -> None: ...
    def release_all(self) -> None: ...
    def close(self) -> None: ...


class DryRunInputBackend:
    """In-memory backend that records pressed keys/buttons, mouse deltas, and recent events."""

    def __init__(self, max_events: int = 80) -> None:
        self.pressed: set[str] = set()
        self.events: deque[dict[str, Any]] = deque(maxlen=max_events)
        self.mouse_dx_total: int = 0
        self.mouse_dy_total: int = 0
        self.wheel_total: int = 0
        self._batching: bool = False
        self._kbd_dirty: bool = False
        self._mouse_dirty: bool = False

    def begin_batch(self) -> None:
        self._batching = True
        self._kbd_dirty = False
        self._mouse_dirty = False

    def flush(self) -> None:
        self._batching = False
        if self._kbd_dirty:
            self._kbd_ui.syn()
            self._kbd_dirty = False
        if self._mouse_dirty:
            self._mouse_ui.syn()
            self._mouse_dirty = False

    def _syn_kbd(self) -> None:
        if self._batching:
            self._kbd_dirty = True
        else:
            self._kbd_ui.syn()

    def _syn_mouse(self) -> None:
        if self._batching:
            self._mouse_dirty = True
        else:
            self._mouse_ui.syn()
        self.last_mouse_dx: int = 0
        self.last_mouse_dy: int = 0

    def _record(self, kind: str, detail: str) -> None:
        self.events.append({"ts": round(time.time(), 3), "kind": kind, "detail": detail})

    def press(self, code: str) -> None:
        if code == "wheel_up":
            self.scroll_wheel(1)
            return
        if code == "wheel_down":
            self.scroll_wheel(-1)
            return
        if code not in self.pressed:
            self.pressed.add(code)
            self._record("down", code)

    def release(self, code: str) -> None:
        if code in WHEEL_OUTPUTS:
            return
        if code in self.pressed:
            self.pressed.discard(code)
            self._record("up", code)

    def move_mouse(self, dx: int, dy: int) -> None:
        self.last_mouse_dx = dx
        self.last_mouse_dy = dy
        if dx != 0 or dy != 0:
            self.mouse_dx_total += dx
            self.mouse_dy_total += dy

    def scroll_wheel(self, delta: int) -> None:
        if delta != 0:
            self.wheel_total += delta
            self._record("wheel", f"{delta:+d}")

    def release_all(self) -> None:
        for code in sorted(self.pressed):
            self.release(code)
        self.last_mouse_dx = 0
        self.last_mouse_dy = 0

    def close(self) -> None:
        self.release_all()


class UInputMouseKeyboardBackend:
    """
    Kernel-level Linux /dev/uinput backend with separate virtual Keyboard and Mouse devices.
    Splitting keyboard and mouse ensures libinput / KDE Plasma Wayland recognizes both reliably.
    """

    def __init__(self) -> None:
        try:
            from evdev import UInput, ecodes  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "python-evdev がインストールされていません。"
                "Arch Linux では `sudo pacman -S python-evdev` を実行してください。"
            ) from exc

        self._ecodes = ecodes
        self._key_map = self._build_key_map(ecodes)
        self._mouse_btn_map = {
            "mouse_left": ecodes.BTN_LEFT,
            "mouse_right": ecodes.BTN_RIGHT,
            "mouse_middle": ecodes.BTN_MIDDLE,
            "mouse_side": ecodes.BTN_SIDE,
            "mouse_extra": ecodes.BTN_EXTRA,
        }

        self._kbd_ui = UInput(
            {ecodes.EV_KEY: sorted(set(self._key_map.values()))},
            name="MocapStreamer Virtual Keyboard",
        )
        self._mouse_ui = UInput(
            {
                ecodes.EV_KEY: sorted(set(self._mouse_btn_map.values())),
                ecodes.EV_REL: [ecodes.REL_X, ecodes.REL_Y, ecodes.REL_WHEEL],
            },
            name="MocapStreamer Virtual Mouse",
        )
        self.pressed: set[str] = set()
        self.events: deque[dict[str, Any]] = deque(maxlen=80)
        self.last_mouse_dx: int = 0
        self.last_mouse_dy: int = 0
        self.mouse_dx_total: int = 0
        self.mouse_dy_total: int = 0
        self.wheel_total: int = 0
        self._batching: bool = False
        self._kbd_dirty: bool = False
        self._mouse_dirty: bool = False

    def begin_batch(self) -> None:
        self._batching = True
        self._kbd_dirty = False
        self._mouse_dirty = False

    def flush(self) -> None:
        self._batching = False
        if self._kbd_dirty:
            self._kbd_ui.syn()
            self._kbd_dirty = False
        if self._mouse_dirty:
            self._mouse_ui.syn()
            self._mouse_dirty = False

    def _syn_kbd(self) -> None:
        if self._batching:
            self._kbd_dirty = True
        else:
            self._kbd_ui.syn()

    def _syn_mouse(self) -> None:
        if self._batching:
            self._mouse_dirty = True
        else:
            self._mouse_ui.syn()

    @staticmethod
    def _build_key_map(ecodes: Any) -> dict[str, int]:
        mapping: dict[str, int] = {
            "space": ecodes.KEY_SPACE,
            "enter": ecodes.KEY_ENTER,
            "return": ecodes.KEY_ENTER,
            "esc": ecodes.KEY_ESC,
            "escape": ecodes.KEY_ESC,
            "tab": ecodes.KEY_TAB,
            "shift": ecodes.KEY_LEFTSHIFT,
            "lshift": ecodes.KEY_LEFTSHIFT,
            "rshift": ecodes.KEY_RIGHTSHIFT,
            "ctrl": ecodes.KEY_LEFTCTRL,
            "lctrl": ecodes.KEY_LEFTCTRL,
            "rctrl": ecodes.KEY_RIGHTCTRL,
            "alt": ecodes.KEY_LEFTALT,
            "lalt": ecodes.KEY_LEFTALT,
            "ralt": ecodes.KEY_RIGHTALT,
            "up": ecodes.KEY_UP,
            "down": ecodes.KEY_DOWN,
            "left": ecodes.KEY_LEFT,
            "right": ecodes.KEY_RIGHT,
            "backspace": ecodes.KEY_BACKSPACE,
            "delete": ecodes.KEY_DELETE,
            "home": ecodes.KEY_HOME,
            "end": ecodes.KEY_END,
            "pageup": ecodes.KEY_PAGEUP,
            "pagedown": ecodes.KEY_PAGEDOWN,
        }
        for ch in "abcdefghijklmnopqrstuvwxyz":
            mapping[ch] = getattr(ecodes, f"KEY_{ch.upper()}")
        for digit in "0123456789":
            mapping[digit] = getattr(ecodes, f"KEY_{digit}")
        for num in range(1, 13):
            mapping[f"f{num}"] = getattr(ecodes, f"KEY_F{num}")
        return mapping

    def _record(self, kind: str, detail: str) -> None:
        self.events.append({"ts": round(time.time(), 3), "kind": kind, "detail": detail})

    def press(self, code: str) -> None:
        lower = code.lower()
        if lower == "wheel_up":
            self.scroll_wheel(1)
            return
        if lower == "wheel_down":
            self.scroll_wheel(-1)
            return
        if lower in self.pressed:
            return
        if lower in self._mouse_btn_map:
            self.pressed.add(lower)
            self._mouse_ui.write(self._ecodes.EV_KEY, self._mouse_btn_map[lower], 1)
            self._syn_mouse()
            self._record("down", lower)
            return
        if lower in self._key_map:
            self.pressed.add(lower)
            self._kbd_ui.write(self._ecodes.EV_KEY, self._key_map[lower], 1)
            self._syn_kbd()
            self._record("down", lower)
            return
        raise ValueError(f"Unsupported output key/button: {code!r}")

    def release(self, code: str) -> None:
        lower = code.lower()
        if lower in WHEEL_OUTPUTS or lower not in self.pressed:
            return
        self.pressed.discard(lower)
        if lower in self._mouse_btn_map:
            self._mouse_ui.write(self._ecodes.EV_KEY, self._mouse_btn_map[lower], 0)
            self._syn_mouse()
            self._record("up", lower)
        elif lower in self._key_map:
            self._kbd_ui.write(self._ecodes.EV_KEY, self._key_map[lower], 0)
            self._syn_kbd()
            self._record("up", lower)

    def move_mouse(self, dx: int, dy: int) -> None:
        self.last_mouse_dx = dx
        self.last_mouse_dy = dy
        if dx == 0 and dy == 0:
            return
        if dx != 0:
            self._mouse_ui.write(self._ecodes.EV_REL, self._ecodes.REL_X, dx)
            self.mouse_dx_total += dx
        if dy != 0:
            self._mouse_ui.write(self._ecodes.EV_REL, self._ecodes.REL_Y, dy)
            self.mouse_dy_total += dy
        self._syn_mouse()

    def scroll_wheel(self, delta: int) -> None:
        if delta == 0:
            return
        self._mouse_ui.write(self._ecodes.EV_REL, self._ecodes.REL_WHEEL, delta)
        self._syn_mouse()
        self.wheel_total += delta
        self._record("wheel", f"{delta:+d}")

    def release_all(self) -> None:
        was_batching = self._batching
        self.begin_batch()
        try:
            for code in sorted(self.pressed):
                self.release(code)
        finally:
            if not was_batching:
                self.flush()
        self.last_mouse_dx = 0
        self.last_mouse_dy = 0

    def close(self) -> None:
        self.release_all()
        self._kbd_ui.close()
        self._mouse_ui.close()


class WindowsSendInputBackend:
    """
    Windows native keyboard/mouse/wheel backend using Win32 SendInput via stdlib ctypes.
    Requires zero external packages on Windows 10/11.
    """

    INPUT_MOUSE = 0
    INPUT_KEYBOARD = 1

    KEYEVENTF_EXTENDEDKEY = 0x0001
    KEYEVENTF_KEYUP = 0x0002
    KEYEVENTF_SCANCODE = 0x0008

    MOUSEEVENTF_MOVE = 0x0001
    MOUSEEVENTF_LEFTDOWN = 0x0002
    MOUSEEVENTF_LEFTUP = 0x0004
    MOUSEEVENTF_RIGHTDOWN = 0x0008
    MOUSEEVENTF_RIGHTUP = 0x0010
    MOUSEEVENTF_MIDDLEDOWN = 0x0020
    MOUSEEVENTF_MIDDLEUP = 0x0040
    MOUSEEVENTF_XDOWN = 0x0080
    MOUSEEVENTF_XUP = 0x0100
    MOUSEEVENTF_WHEEL = 0x0800

    XBUTTON1 = 0x0001
    XBUTTON2 = 0x0002
    WHEEL_DELTA = 120

    _EXTENDED_KEYS: frozenset[str] = frozenset({
        "up", "down", "left", "right", "delete", "home", "end",
        "pageup", "pagedown", "rctrl", "ralt",
    })

    _VK_MAP: dict[str, int] = {
        "space": 0x20,
        "enter": 0x0D,
        "return": 0x0D,
        "esc": 0x1B,
        "escape": 0x1B,
        "tab": 0x09,
        "shift": 0xA0,
        "lshift": 0xA0,
        "rshift": 0xA1,
        "ctrl": 0xA2,
        "lctrl": 0xA2,
        "rctrl": 0xA3,
        "alt": 0xA4,
        "lalt": 0xA4,
        "ralt": 0xA5,
        "up": 0x26,
        "down": 0x28,
        "left": 0x25,
        "right": 0x27,
        "backspace": 0x08,
        "delete": 0x2E,
        "home": 0x24,
        "end": 0x23,
        "pageup": 0x21,
        "pagedown": 0x22,
        **{ch: ord(ch.upper()) for ch in "abcdefghijklmnopqrstuvwxyz"},
        **{d: ord(d) for d in "0123456789"},
        **{f"f{n}": 0x6F + n for n in range(1, 13)},
    }

    # Standard PS/2 Set 1 hardware scan codes for DirectInput / fullscreen 3D game compatibility
    _SCANCODE_MAP: dict[str, int] = {
        "esc": 0x01, "escape": 0x01,
        "1": 0x02, "2": 0x03, "3": 0x04, "4": 0x05, "5": 0x06,
        "6": 0x07, "7": 0x08, "8": 0x09, "9": 0x0A, "0": 0x0B,
        "backspace": 0x0E, "tab": 0x0F,
        "q": 0x10, "w": 0x11, "e": 0x12, "r": 0x13, "t": 0x14,
        "y": 0x15, "u": 0x16, "i": 0x17, "o": 0x18, "p": 0x19,
        "enter": 0x1C, "return": 0x1C,
        "ctrl": 0x1D, "lctrl": 0x1D, "rctrl": 0x1D,
        "a": 0x1E, "s": 0x1F, "d": 0x20, "f": 0x21, "g": 0x22,
        "h": 0x23, "j": 0x24, "k": 0x25, "l": 0x26,
        "shift": 0x2A, "lshift": 0x2A,
        "z": 0x2C, "x": 0x2D, "c": 0x2E, "v": 0x2F, "b": 0x30,
        "n": 0x31, "m": 0x32,
        "rshift": 0x36,
        "alt": 0x38, "lalt": 0x38, "ralt": 0x38,
        "space": 0x39,
        "f1": 0x3B, "f2": 0x3C, "f3": 0x3D, "f4": 0x3E, "f5": 0x3F,
        "f6": 0x40, "f7": 0x41, "f8": 0x42, "f9": 0x43, "f10": 0x44,
        "home": 0x47, "up": 0x48, "pageup": 0x49,
        "left": 0x4B, "right": 0x4D,
        "end": 0x4F, "down": 0x50, "pagedown": 0x51,
        "delete": 0x53,
        "f11": 0x57, "f12": 0x58,
    }

    _MOUSE_BTN_EVENTS: dict[str, tuple[int, int, int]] = {
        "mouse_left": (MOUSEEVENTF_LEFTDOWN, MOUSEEVENTF_LEFTUP, 0),
        "mouse_right": (MOUSEEVENTF_RIGHTDOWN, MOUSEEVENTF_RIGHTUP, 0),
        "mouse_middle": (MOUSEEVENTF_MIDDLEDOWN, MOUSEEVENTF_MIDDLEUP, 0),
        "mouse_side": (MOUSEEVENTF_XDOWN, MOUSEEVENTF_XUP, XBUTTON1),
        "mouse_extra": (MOUSEEVENTF_XDOWN, MOUSEEVENTF_XUP, XBUTTON2),
    }

    def __init__(self, send_input_fn: Optional[Callable[[list[dict[str, Any]]], None]] = None) -> None:
        self._custom_send_fn = send_input_fn
        self._user32: Any = None
        self._input_struct: Any = None
        self._mouse_struct: Any = None
        self._kbd_struct: Any = None
        self._union_struct: Any = None

        if send_input_fn is None:
            if sys.platform != "win32":
                raise RuntimeError("WindowsSendInputBackend は Windows 環境でのみ利用できます。")
            self._init_ctypes()

        self.pressed: set[str] = set()
        self.events: deque[dict[str, Any]] = deque(maxlen=80)
        self.last_mouse_dx: int = 0
        self.last_mouse_dy: int = 0
        self.mouse_dx_total: int = 0
        self.mouse_dy_total: int = 0
        self.wheel_total: int = 0
        self._batching: bool = False
        self._queue: list[dict[str, Any]] = []

    def _init_ctypes(self) -> None:
        import ctypes
        from ctypes import wintypes

        ulong_ptr = wintypes.WPARAM

        class MOUSEINPUT(ctypes.Structure):
            _fields_ = [
                ("dx", wintypes.LONG),
                ("dy", wintypes.LONG),
                ("mouseData", wintypes.DWORD),
                ("dwFlags", wintypes.DWORD),
                ("time", wintypes.DWORD),
                ("dwExtraInfo", ulong_ptr),
            ]

        class KEYBDINPUT(ctypes.Structure):
            _fields_ = [
                ("wVk", wintypes.WORD),
                ("wScan", wintypes.WORD),
                ("dwFlags", wintypes.DWORD),
                ("time", wintypes.DWORD),
                ("dwExtraInfo", ulong_ptr),
            ]

        class HARDWAREINPUT(ctypes.Structure):
            _fields_ = [
                ("uMsg", wintypes.DWORD),
                ("wParamL", wintypes.WORD),
                ("wParamH", wintypes.WORD),
            ]

        class _INPUTUNION(ctypes.Union):
            _fields_ = [
                ("mi", MOUSEINPUT),
                ("ki", KEYBDINPUT),
                ("hi", HARDWAREINPUT),
            ]

        class INPUT(ctypes.Structure):
            _anonymous_ = ("u",)
            _fields_ = [
                ("type", wintypes.DWORD),
                ("u", _INPUTUNION),
            ]

        self._ctypes = ctypes
        self._mouse_struct = MOUSEINPUT
        self._kbd_struct = KEYBDINPUT
        self._union_struct = _INPUTUNION
        self._input_struct = INPUT
        self._user32 = ctypes.WinDLL("user32", use_last_error=True)

    def _record(self, kind: str, detail: str) -> None:
        self.events.append({"ts": round(time.time(), 3), "kind": kind, "detail": detail})

    def _emit(self, item: dict[str, Any]) -> None:
        self._queue.append(item)
        if not self._batching:
            self._dispatch()

    def _dispatch(self) -> None:
        if not self._queue:
            return
        batch = self._queue
        self._queue = []
        if self._custom_send_fn is not None:
            self._custom_send_fn(batch)
            return

        ctypes = self._ctypes
        arr = (self._input_struct * len(batch))()
        for idx, item in enumerate(batch):
            if item["kind"] == "mouse":
                arr[idx].type = self.INPUT_MOUSE
                arr[idx].mi = self._mouse_struct(
                    dx=int(item.get("dx", 0)),
                    dy=int(item.get("dy", 0)),
                    mouseData=int(item.get("data", 0)) & 0xFFFFFFFF,
                    dwFlags=int(item.get("flags", 0)),
                    time=0,
                    dwExtraInfo=0,
                )
            else:
                arr[idx].type = self.INPUT_KEYBOARD
                arr[idx].ki = self._kbd_struct(
                    wVk=0 if (int(item.get("flags", 0)) & self.KEYEVENTF_SCANCODE) else int(item.get("vk", 0)),
                    wScan=int(item.get("scan", 0)),
                    dwFlags=int(item.get("flags", 0)),
                    time=0,
                    dwExtraInfo=0,
                )
        self._user32.SendInput(len(batch), ctypes.byref(arr), ctypes.sizeof(self._input_struct))

    def begin_batch(self) -> None:
        self._batching = True

    def flush(self) -> None:
        self._batching = False
        self._dispatch()

    def press(self, code: str) -> None:
        lower = code.lower()
        if lower == "wheel_up":
            self.scroll_wheel(1)
            return
        if lower == "wheel_down":
            self.scroll_wheel(-1)
            return
        if lower in self.pressed:
            return
        if lower in self._MOUSE_BTN_EVENTS:
            down_flag, _up_flag, data = self._MOUSE_BTN_EVENTS[lower]
            self.pressed.add(lower)
            self._emit({"kind": "mouse", "flags": down_flag, "data": data})
            self._record("down", lower)
            return
        if lower in self._VK_MAP:
            scan = self._SCANCODE_MAP.get(lower, 0)
            flags = self.KEYEVENTF_EXTENDEDKEY if lower in self._EXTENDED_KEYS else 0
            if scan:
                flags |= self.KEYEVENTF_SCANCODE
            self.pressed.add(lower)
            self._emit({"kind": "kbd", "vk": self._VK_MAP[lower], "scan": scan, "flags": flags})
            self._record("down", lower)
            return
        raise ValueError(f"Unsupported output key/button: {code!r}")

    def release(self, code: str) -> None:
        lower = code.lower()
        if lower in WHEEL_OUTPUTS or lower not in self.pressed:
            return
        self.pressed.discard(lower)
        if lower in self._MOUSE_BTN_EVENTS:
            _down_flag, up_flag, data = self._MOUSE_BTN_EVENTS[lower]
            self._emit({"kind": "mouse", "flags": up_flag, "data": data})
            self._record("up", lower)
        elif lower in self._VK_MAP:
            scan = self._SCANCODE_MAP.get(lower, 0)
            flags = self.KEYEVENTF_KEYUP | (self.KEYEVENTF_EXTENDEDKEY if lower in self._EXTENDED_KEYS else 0)
            if scan:
                flags |= self.KEYEVENTF_SCANCODE
            self._emit({"kind": "kbd", "vk": self._VK_MAP[lower], "scan": scan, "flags": flags})
            self._record("up", lower)

    def move_mouse(self, dx: int, dy: int) -> None:
        self.last_mouse_dx = dx
        self.last_mouse_dy = dy
        if dx == 0 and dy == 0:
            return
        self.mouse_dx_total += dx
        self.mouse_dy_total += dy
        self._emit({"kind": "mouse", "flags": self.MOUSEEVENTF_MOVE, "dx": dx, "dy": dy})

    def scroll_wheel(self, delta: int) -> None:
        if delta == 0:
            return
        self.wheel_total += delta
        self._emit({"kind": "mouse", "flags": self.MOUSEEVENTF_WHEEL, "data": delta * self.WHEEL_DELTA})
        self._record("wheel", f"{delta:+d}")

    def release_all(self) -> None:
        was_batching = self._batching
        self.begin_batch()
        try:
            for code in sorted(self.pressed):
                self.release(code)
        finally:
            if not was_batching:
                self.flush()
        self.last_mouse_dx = 0
        self.last_mouse_dy = 0

    def close(self) -> None:
        self.release_all()


def create_native_input_backend(platform: Optional[str] = None) -> InputBackend:
    """Select the appropriate OS-native input backend (Windows SendInput or Linux uinput)."""
    target = sys.platform if platform is None else platform
    if target == "win32":
        return WindowsSendInputBackend()
    return UInputMouseKeyboardBackend()


# ---------------------------------------------------------------------------
# User-Configurable Rule & Profile Models
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Condition:
    channel: str
    op: str = ">="
    value: float = 0.7
    value_max: Optional[float] = None
    hysteresis: float = 0.05

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "channel": self.channel,
            "op": self.op,
            "value": self.value,
            "hysteresis": self.hysteresis,
        }
        if self.value_max is not None:
            out["value_max"] = self.value_max
        return out

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Condition":
        channel = str(data["channel"])
        op = str(data.get("op", ">="))
        if op not in VALID_OPS:
            raise ValueError(f"Unsupported condition op: {op!r}")
        value = float(data.get("value", 0.5))
        vmax_raw = data.get("value_max")
        value_max = None if vmax_raw is None or vmax_raw == "" else float(vmax_raw)
        hysteresis = max(0.0, float(data.get("hysteresis", 0.05)))
        return cls(
            channel=channel,
            op=op,
            value=value,
            value_max=value_max,
            hysteresis=hysteresis,
        )


@dataclass(frozen=True)
class ActionRule:
    id: str
    name: str
    conditions: tuple[Condition, ...]
    outputs: tuple[str, ...]
    mode: str = "hold"  # "hold" or "tap"
    tap_ms: int = 80
    cooldown_ms: int = 200
    enabled: bool = True
    suppresses: tuple[str, ...] = field(default_factory=tuple)
    haptic: str = ""  # "", "right", "left", "both"
    haptic_repeat_ms: int = 0  # 0 = single pulse on press; >0 = repeat while held

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "id": self.id,
            "name": self.name,
            "enabled": self.enabled,
            "conditions": [c.to_dict() for c in self.conditions],
            "outputs": list(self.outputs),
            "mode": self.mode,
            "tap_ms": self.tap_ms,
            "cooldown_ms": self.cooldown_ms,
            "suppresses": list(self.suppresses),
        }
        if self.haptic:
            out["haptic"] = self.haptic
        if self.haptic_repeat_ms > 0:
            out["haptic_repeat_ms"] = self.haptic_repeat_ms
        return out

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "ActionRule":
        mode = str(data.get("mode", "hold")).lower()
        if mode not in ("hold", "tap"):
            raise ValueError(f"Unsupported rule mode: {mode!r}")
        haptic_raw = str(data.get("haptic", "") or "").strip().lower()
        if haptic_raw not in ("", "right", "left", "both"):
            raise ValueError(f"Unsupported haptic target: {haptic_raw!r}")
        return cls(
            id=str(data["id"]),
            name=str(data.get("name") or data["id"]),
            enabled=bool(data.get("enabled", True)),
            conditions=tuple(Condition.from_dict(c) for c in (data.get("conditions") or [])),
            outputs=tuple(str(o).lower() for o in (data.get("outputs") or []) if str(o).strip()),
            mode=mode,
            tap_ms=max(10, int(data.get("tap_ms", 80))),
            cooldown_ms=max(0, int(data.get("cooldown_ms", 200))),
            suppresses=tuple(str(s) for s in (data.get("suppresses") or [])),
            haptic=haptic_raw,
            haptic_repeat_ms=max(0, int(data.get("haptic_repeat_ms", 0))),
        )


@dataclass(frozen=True)
class AxisRule:
    id: str
    name: str
    channel: str
    target: str = "mouse_x"  # "mouse_x", "mouse_y", "mouse_wheel"
    center: float = 0.0
    deadzone: float = 5.0
    sensitivity: float = 20.0
    curve: float = 1.2
    max_speed: float = 1200.0
    invert: bool = False
    enabled: bool = True
    smoothing: float = 0.0  # 0.0 = instant, 0.0..0.95 = silky velocity interpolation
    axis_mode: str = "rate"  # "rate", "relative" (1:1 delta), "hybrid" (1:1 center + rate edge)
    edge_zone: float = 20.0  # hybrid threshold from center where rate turning begins
    conditions: tuple[Condition, ...] = field(default_factory=tuple)

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "id": self.id,
            "name": self.name,
            "enabled": self.enabled,
            "channel": self.channel,
            "target": self.target,
            "center": self.center,
            "deadzone": self.deadzone,
            "sensitivity": self.sensitivity,
            "curve": self.curve,
            "max_speed": self.max_speed,
            "invert": self.invert,
            "conditions": [c.to_dict() for c in self.conditions],
        }
        if self.smoothing > 0.0:
            out["smoothing"] = round(self.smoothing, 3)
        if self.axis_mode != "rate":
            out["axis_mode"] = self.axis_mode
        if self.axis_mode == "hybrid" or self.edge_zone != 20.0:
            out["edge_zone"] = self.edge_zone
        return out

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "AxisRule":
        target = str(data.get("target", "mouse_x")).lower()
        if target not in VALID_AXIS_TARGETS:
            raise ValueError(f"Unsupported axis target: {target!r}")
        axis_mode = str(data.get("axis_mode", "rate") or "rate").strip().lower()
        if axis_mode not in VALID_AXIS_MODES:
            raise ValueError(f"Unsupported axis mode: {axis_mode!r}")
        return cls(
            id=str(data["id"]),
            name=str(data.get("name") or data["id"]),
            enabled=bool(data.get("enabled", True)),
            channel=str(data["channel"]),
            target=target,
            center=float(data.get("center", 0.0)),
            deadzone=max(0.0, float(data.get("deadzone", 5.0))),
            sensitivity=max(0.0, float(data.get("sensitivity", 20.0))),
            curve=max(0.2, min(4.0, float(data.get("curve", 1.2)))),
            max_speed=max(1.0, float(data.get("max_speed", 1200.0))),
            invert=bool(data.get("invert", False)),
            smoothing=max(0.0, min(0.95, float(data.get("smoothing", 0.0)))),
            axis_mode=axis_mode,
            edge_zone=max(0.0, float(data.get("edge_zone", 20.0))),
            conditions=tuple(Condition.from_dict(c) for c in (data.get("conditions") or [])),
        )


@dataclass(frozen=True)
class MapperProfile:
    name: str
    action_rules: tuple[ActionRule, ...] = field(default_factory=tuple)
    axis_rules: tuple[AxisRule, ...] = field(default_factory=tuple)

    def to_dict(self) -> dict[str, Any]:
        return {
            "version": 2,
            "name": self.name,
            "action_rules": [r.to_dict() for r in self.action_rules],
            "axis_rules": [a.to_dict() for a in self.axis_rules],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "MapperProfile":
        return cls(
            name=str(data.get("name", "Untitled Profile")),
            action_rules=tuple(ActionRule.from_dict(r) for r in (data.get("action_rules") or [])),
            axis_rules=tuple(AxisRule.from_dict(a) for a in (data.get("axis_rules") or [])),
        )

    @classmethod
    def from_json_file(cls, path: str | Path) -> "MapperProfile":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(data)

    def save_json_file(self, path: str | Path) -> None:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            json.dumps(self.to_dict(), ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )


# ---------------------------------------------------------------------------
# Evaluation Logic & Unified Mapper Engine
# ---------------------------------------------------------------------------


def evaluate_condition(
    cond: Condition, snapshot: SensorSnapshot, currently_active: bool
) -> bool:
    """Evaluate a single numeric condition with hysteresis against a SensorSnapshot."""
    if not snapshot.is_channel_available(cond.channel):
        return False

    val = snapshot.values.get(cond.channel)
    if val is None:
        return False

    h = cond.hysteresis
    if cond.op == ">=":
        threshold = (cond.value - h) if currently_active else cond.value
        return val >= threshold
    if cond.op == "<=":
        threshold = (cond.value + h) if currently_active else cond.value
        return val <= threshold
    if cond.op == "between":
        hi = cond.value if cond.value_max is None else cond.value_max
        lo, hi = (cond.value, hi) if cond.value <= hi else (hi, cond.value)
        if currently_active:
            return (lo - h) <= val <= (hi + h)
        return lo <= val <= hi
    if cond.op == "outside":
        hi = cond.value if cond.value_max is None else cond.value_max
        lo, hi = (cond.value, hi) if cond.value <= hi else (hi, cond.value)
        if currently_active:
            return val <= (lo + h) or val >= (hi - h)
        return val <= lo or val >= hi

    return False


def compute_axis_velocity(rule: AxisRule, value: float) -> float:
    """Compute signed output speed (units/sec) from a sensor channel value."""
    offset = value - rule.center
    mag = abs(offset)
    if mag <= rule.deadzone:
        return 0.0

    effective = mag - rule.deadzone
    speed = (effective ** rule.curve) * rule.sensitivity
    speed = min(speed, rule.max_speed)
    sign = 1.0 if offset >= 0.0 else -1.0
    if rule.invert:
        sign = -sign
    return sign * speed


class UnifiedMapperEngine:
    """Evaluates ActionRules and AxisRules on every tick and drives an InputBackend."""

    def __init__(
        self,
        profile: MapperProfile,
        backend: InputBackend,
        on_haptic: Optional[Callable[[str, str], None]] = None,
    ) -> None:
        self._lock = threading.RLock()
        self.profile = profile
        self.backend = backend
        self.on_haptic = on_haptic

        self._cond_states: dict[tuple[str, int], bool] = {}
        self._rule_active: dict[str, bool] = {}
        self._axis_active: dict[str, bool] = {}
        self._last_tap_at: dict[str, float] = {}
        self._last_haptic_at: dict[str, float] = {}
        self._tap_release_at: dict[tuple[str, str], float] = {}
        self._held_outputs: set[str] = set()
        self._axis_accum: dict[str, float] = {"mouse_x": 0.0, "mouse_y": 0.0, "mouse_wheel": 0.0}
        self._axis_smoothed: dict[str, float] = {}
        self._axis_prev_val: dict[str, float] = {}
        self._axis_filtered_val: dict[str, float] = {}
        self._last_tick: Optional[float] = None
        self._active_rule_ids: set[str] = set()
        self._active_axis_ids: set[str] = set()

    def set_profile(self, profile: MapperProfile) -> None:
        with self._lock:
            self.release_all()
            self.profile = profile
            self._cond_states.clear()
            self._rule_active.clear()
            self._axis_active.clear()
            self._last_tap_at.clear()
            self._last_haptic_at.clear()
            self._axis_accum = {"mouse_x": 0.0, "mouse_y": 0.0, "mouse_wheel": 0.0}
            self._axis_smoothed.clear()
            self._axis_prev_val.clear()
            self._axis_filtered_val.clear()

    def set_backend(self, backend: InputBackend) -> None:
        with self._lock:
            old = self.backend
            self.release_all()
            self.backend = backend
            try:
                old.close()
            except Exception:
                pass

    def release_all(self) -> None:
        with self._lock:
            self.backend.release_all()
            self._held_outputs.clear()
            self._tap_release_at.clear()
            self._active_rule_ids.clear()
            self._active_axis_ids.clear()

    def status_snapshot(self) -> dict[str, Any]:
        with self._lock:
            events = list(getattr(self.backend, "events", ()))[-25:]
            return {
                "pressed": sorted(self._held_outputs),
                "active_rules": sorted(self._active_rule_ids),
                "active_axes": sorted(self._active_axis_ids),
                "last_mouse_dx": int(getattr(self.backend, "last_mouse_dx", 0)),
                "last_mouse_dy": int(getattr(self.backend, "last_mouse_dy", 0)),
                "mouse_dx_total": int(getattr(self.backend, "mouse_dx_total", 0)),
                "mouse_dy_total": int(getattr(self.backend, "mouse_dy_total", 0)),
                "wheel_total": int(getattr(self.backend, "wheel_total", 0)),
                "events": events,
            }

    def update(self, snapshot: SensorSnapshot, now: Optional[float] = None) -> dict[str, Any]:
        """Advance engine by one tick using the latest SensorSnapshot."""
        ts = time.monotonic() if now is None else now
        with self._lock:
            dt = 0.0167 if self._last_tick is None else max(0.0, min(0.1, ts - self._last_tick))
            self._last_tick = ts

            # 1. Evaluate ActionRule conditions
            matched: dict[str, bool] = {}
            suppressed: set[str] = set()
            for rule in self.profile.action_rules:
                if not rule.enabled or not rule.conditions or not rule.outputs:
                    matched[rule.id] = False
                    continue
                all_ok = True
                for idx, cond in enumerate(rule.conditions):
                    key = (f"act:{rule.id}", idx)
                    prev = self._cond_states.get(key, False)
                    cur = evaluate_condition(cond, snapshot, prev)
                    self._cond_states[key] = cur
                    if not cur:
                        all_ok = False
                matched[rule.id] = all_ok
                if all_ok:
                    suppressed.update(rule.suppresses)

            # 2. Compute desired held keys/buttons & tap pulses
            desired_outputs: set[str] = set()
            active_rules: set[str] = set()
            haptic_events: list[tuple[str, str]] = []
            wheel_clicks = 0

            for rule in self.profile.action_rules:
                was_active = self._rule_active.get(rule.id, False)
                now_active = matched.get(rule.id, False) and (rule.id not in suppressed)
                self._rule_active[rule.id] = now_active
                if now_active:
                    active_rules.add(rule.id)

                if rule.haptic and now_active:
                    last_h = self._last_haptic_at.get(rule.id, -1e9)
                    if not was_active:
                        self._last_haptic_at[rule.id] = ts
                        haptic_events.append((rule.id, rule.haptic))
                    elif rule.haptic_repeat_ms > 0 and (ts - last_h) * 1000.0 >= max(120, rule.haptic_repeat_ms):
                        self._last_haptic_at[rule.id] = ts
                        haptic_events.append((rule.id, rule.haptic))

                if rule.mode == "hold":
                    if now_active:
                        for out in rule.outputs:
                            if out == "wheel_up":
                                if not was_active:
                                    wheel_clicks += 1
                            elif out == "wheel_down":
                                if not was_active:
                                    wheel_clicks -= 1
                            else:
                                desired_outputs.add(out)
                elif rule.mode == "tap":
                    if now_active and not was_active:
                        last_tap = self._last_tap_at.get(rule.id, -1e9)
                        if (ts - last_tap) * 1000.0 >= rule.cooldown_ms:
                            self._last_tap_at[rule.id] = ts
                            release_at = ts + rule.tap_ms / 1000.0
                            for out in rule.outputs:
                                if out == "wheel_up":
                                    wheel_clicks += 1
                                elif out == "wheel_down":
                                    wheel_clicks -= 1
                                else:
                                    self._tap_release_at[(rule.id, out)] = release_at

            expired = []
            for token, release_at in self._tap_release_at.items():
                if ts < release_at:
                    desired_outputs.add(token[1])
                else:
                    expired.append(token)
            for token in expired:
                del self._tap_release_at[token]

            # 3. Emit button/key transitions + 4. Axis outputs in one batched backend flush
            begin_batch = getattr(self.backend, "begin_batch", None)
            flush_batch = getattr(self.backend, "flush", None)
            if callable(begin_batch):
                begin_batch()
            try:
                for out in sorted(self._held_outputs - desired_outputs):
                    self.backend.release(out)
                for out in sorted(desired_outputs - self._held_outputs):
                    self.backend.press(out)
                self._held_outputs = desired_outputs
                self._active_rule_ids = active_rules

                # 4. Evaluate continuous AxisRules (mouse X/Y & wheel)
                vel: dict[str, float] = {"mouse_x": 0.0, "mouse_y": 0.0, "mouse_wheel": 0.0}
                direct_delta: dict[str, float] = {"mouse_x": 0.0, "mouse_y": 0.0, "mouse_wheel": 0.0}
                active_axes: set[str] = set()
                for axis in self.profile.axis_rules:
                    if not axis.enabled:
                        self._axis_active[axis.id] = False
                        self._axis_smoothed[axis.id] = 0.0
                        self._axis_prev_val.pop(axis.id, None)
                        self._axis_filtered_val.pop(axis.id, None)
                        continue
                    if not snapshot.is_channel_available(axis.channel):
                        self._axis_active[axis.id] = False
                        self._axis_smoothed[axis.id] = 0.0
                        self._axis_prev_val.pop(axis.id, None)
                        self._axis_filtered_val.pop(axis.id, None)
                        continue

                    gate_ok = True
                    for idx, cond in enumerate(axis.conditions):
                        key = (f"axis:{axis.id}", idx)
                        prev = self._cond_states.get(key, False)
                        cur = evaluate_condition(cond, snapshot, prev)
                        self._cond_states[key] = cur
                        if not cur:
                            gate_ok = False
                    if not gate_ok:
                        self._axis_active[axis.id] = False
                        self._axis_smoothed[axis.id] = 0.0
                        self._axis_prev_val.pop(axis.id, None)
                        self._axis_filtered_val.pop(axis.id, None)
                        continue

                    raw_val = snapshot.values.get(axis.channel, 0.0)
                    s = max(0.0, min(0.95, axis.smoothing))
                    if s > 0.0 and dt > 0.0:
                        prev_filt = self._axis_filtered_val.get(axis.id)
                        if prev_filt is None:
                            cur_val = raw_val
                        else:
                            # Input-side low-pass cuts high-frequency spikes before rate/derivative calc
                            in_s = s * (0.75 if axis.axis_mode in ("relative", "hybrid") else 0.65)
                            in_alpha = 1.0 - math.pow(max(1e-6, in_s), dt * 60.0)
                            cur_val = prev_filt + (raw_val - prev_filt) * in_alpha
                        self._axis_filtered_val[axis.id] = cur_val
                    else:
                        cur_val = raw_val
                        self._axis_filtered_val.pop(axis.id, None)

                    prev_val = self._axis_prev_val.get(axis.id)
                    self._axis_prev_val[axis.id] = cur_val

                    use_relative = False
                    raw_speed = 0.0
                    if axis.axis_mode == "relative":
                        use_relative = True
                    elif axis.axis_mode == "hybrid":
                        offset = cur_val - axis.center
                        if abs(offset) <= axis.edge_zone:
                            use_relative = True
                        else:
                            effective = abs(offset) - axis.edge_zone
                            spd = min((effective ** axis.curve) * axis.sensitivity, axis.max_speed)
                            sign = -1.0 if offset < 0.0 else 1.0
                            if axis.invert:
                                sign = -sign
                            raw_speed = sign * spd
                    else:
                        raw_speed = compute_axis_velocity(axis, cur_val)

                    if use_relative:
                        if prev_val is None:
                            dval = 0.0
                        else:
                            dval = cur_val - prev_val
                            if axis.invert:
                                dval = -dval
                        if s > 0.0 and dt > 0.0:
                            # Spread 1:1 delta smoothly across ticks with spike clamp + slew-rate damper
                            target_spd = (dval * axis.sensitivity) / dt
                            if axis.max_speed > 0.0:
                                target_spd = max(-axis.max_speed, min(axis.max_speed, target_spd))
                            prev_spd = self._axis_smoothed.get(axis.id, 0.0)
                            alpha = 1.0 - math.pow(max(1e-6, s), dt * 60.0)
                            spd = prev_spd + (target_spd - prev_spd) * alpha
                            max_accel = max(200.0, axis.max_speed) * (18.0 - 12.0 * s)
                            if abs(target_spd) < 1e-6:
                                max_accel *= 1.5
                            max_delta = max_accel * dt
                            spd = max(prev_spd - max_delta, min(prev_spd + max_delta, spd))
                            if abs(target_spd) < 1e-6 and abs(spd) < 1.0:
                                spd = 0.0
                            self._axis_smoothed[axis.id] = spd
                            is_moving = abs(spd) > 1e-6
                            self._axis_active[axis.id] = is_moving
                            if is_moving:
                                active_axes.add(axis.id)
                                vel[axis.target] += spd
                        else:
                            self._axis_smoothed[axis.id] = 0.0
                            delta_px = dval * axis.sensitivity
                            is_moving = abs(delta_px) > 1e-6
                            self._axis_active[axis.id] = is_moving
                            if is_moving:
                                active_axes.add(axis.id)
                                direct_delta[axis.target] += delta_px
                        continue

                    if s > 0.0 and dt > 0.0:
                        prev_speed = self._axis_smoothed.get(axis.id, 0.0)
                        # Frame-rate-independent EMA anchored at 60Hz (faster decay on stop to feel crisp)
                        base_alpha = 1.0 - s
                        eff_alpha = min(1.0, base_alpha * 1.4) if abs(raw_speed) < 1e-6 else base_alpha
                        alpha = 1.0 - math.pow(max(1e-6, 1.0 - eff_alpha), dt * 60.0)
                        speed = prev_speed + (raw_speed - prev_speed) * alpha
                        # Slew-rate limiter suppresses fast-motion wobble and sudden reversals
                        max_accel = max(200.0, axis.max_speed) * (18.0 - 12.0 * s)
                        if abs(raw_speed) < 1e-6:
                            max_accel *= 1.5
                        max_delta = max_accel * dt
                        speed = max(prev_speed - max_delta, min(prev_speed + max_delta, speed))
                        if abs(raw_speed) < 1e-6 and abs(speed) < 0.5:
                            speed = 0.0
                    else:
                        speed = raw_speed
                    self._axis_smoothed[axis.id] = speed
                    is_moving = abs(speed) > 1e-6
                    self._axis_active[axis.id] = is_moving
                    if is_moving:
                        active_axes.add(axis.id)
                        vel[axis.target] += speed

                self._active_axis_ids = active_axes

                dx = self._consume_axis_delta("mouse_x", vel["mouse_x"], dt, direct_delta["mouse_x"])
                dy = self._consume_axis_delta("mouse_y", vel["mouse_y"], dt, direct_delta["mouse_y"])
                wheel_clicks += self._consume_axis_delta("mouse_wheel", vel["mouse_wheel"], dt, direct_delta["mouse_wheel"])

                self.backend.move_mouse(dx, dy)
                if wheel_clicks != 0:
                    self.backend.scroll_wheel(wheel_clicks)
            finally:
                if callable(flush_batch):
                    flush_batch()

            result = {
                "pressed": sorted(self._held_outputs),
                "active_rules": sorted(self._active_rule_ids),
                "active_axes": sorted(self._active_axis_ids),
                "dx": dx,
                "dy": dy,
                "wheel": wheel_clicks,
            }

        if self.on_haptic is not None and haptic_events:
            for rule_id, target in haptic_events:
                try:
                    self.on_haptic(rule_id, target)
                except Exception:
                    pass

        return result

    def _consume_axis_delta(self, target: str, velocity: float, dt: float, extra_delta: float = 0.0) -> int:
        if abs(velocity) < 1e-6 and abs(extra_delta) < 1e-6:
            # Decay fractional residue so stopping feels crisp
            self._axis_accum[target] = 0.0
            return 0
        total = self._axis_accum[target] + velocity * dt + extra_delta
        whole = int(math.trunc(total))
        self._axis_accum[target] = total - whole
        return whole
