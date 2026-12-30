#!/usr/bin/env python3
"""
MocapStreamer All-in-One Custom Key & Mouse Mapper Application.

Single-process desktop application (no terminal juggling required):
- Embedded BLE manager auto-connects to XIAO nRF52840 Sense gloves
  (MocapGlove-R / MocapGlove-L) and supports sending BLE commands (SHOT / o / b)
- Built-in iPhone UDP receiver (port 9000) + optional external glove UDP (port 9001)
- Real-time 60Hz sensor fusion & Linux /dev/uinput dual-device (Keyboard + Mouse) output
- Local Web UI auto-opens in standalone app window mode (--app=) or default browser
- Single-instance detection: clicking the launcher again reopens the existing UI

Usage:
    python3 mapper_app.py
    # Optional flags: --no-browser, --no-ble, --ble-names MocapGlove-R,MocapGlove-L
"""

from __future__ import annotations

import argparse
import asyncio
import json
import re
import shutil
import subprocess
import threading
import time
import urllib.request
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Optional
from urllib.parse import unquote, urlparse

from ble_glove_bridge import CMD_CHAR_UUID, DATA_CHAR_UUID, decode_ble_packet
from mapper_engine import (
    ALL_OUTPUT_NAMES,
    CHANNEL_SPECS,
    Condition,
    DryRunInputBackend,
    GloveUdpReceiver,
    MapperProfile,
    SensorSnapshot,
    UnifiedMapperEngine,
    build_snapshot,
    create_native_input_backend,
    evaluate_condition,
)
from mocap_receiver import MocapReceiver, format_ip_candidates

BASE_DIR = Path(__file__).resolve().parent
WEB_UI_PATH = BASE_DIR / "web_ui" / "index.html"
DEFAULT_PROFILES_DIR = BASE_DIR / "profiles" / "mapper"
DEFAULT_PROFILE_NAME = "fps_glove_led"
DEFAULT_BLE_NAMES = ("MocapGlove-R", "MocapGlove-L")

APP_BROWSER_BINARIES = (
    "chromium",
    "google-chrome-stable",
    "google-chrome",
    "brave",
    "brave-browser",
    "vivaldi-stable",
    "microsoft-edge-stable",
)


def sanitize_profile_slug(name: str) -> str:
    """Convert a user-supplied profile name into a safe filename stem."""
    cleaned = re.sub(r"[^\w\-]+", "_", name.strip(), flags=re.UNICODE).strip("_")
    if not cleaned:
        raise ValueError("プロファイル名が空です。")
    if len(cleaned) > 64:
        cleaned = cleaned[:64]
    return cleaned


def open_app_window(url: str) -> str:
    """Open the UI in a frameless Chromium app window if available, else default browser."""
    for binary in APP_BROWSER_BINARIES:
        exe = shutil.which(binary)
        if exe:
            try:
                subprocess.Popen(
                    [exe, f"--app={url}", "--new-window"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    start_new_session=True,
                )
                return f"app-window:{binary}"
            except OSError:
                continue

    webbrowser.open(url)
    return "default-browser"


def is_server_running(url: str, timeout: float = 0.4) -> bool:
    """Check whether an instance of mapper_app is already responding on the port."""
    try:
        with urllib.request.urlopen(f"{url}/api/state", timeout=timeout) as resp:
            return resp.status == 200
    except Exception:
        return False


# ---------------------------------------------------------------------------
# Embedded BLE Manager (Replaces separate ble_glove_bridge.py terminal)
# ---------------------------------------------------------------------------


class EmbeddedBleManager:
    """Runs bleak auto-discovery & notifications inside mapper_app in a background thread."""

    def __init__(
        self,
        device_names: tuple[str, ...],
        on_packet: Callable[[dict[str, Any]], None],
        enabled: bool = True,
    ) -> None:
        self.device_names = tuple(n.strip() for n in device_names if n.strip())
        self.on_packet = on_packet
        self.enabled = enabled and bool(self.device_names)

        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._stop_event = threading.Event()
        self._rescan_async: Optional[asyncio.Event] = None
        self._bleak_available: Optional[bool] = None
        self._clients: dict[str, Any] = {}
        self._devices: dict[str, dict[str, Any]] = {
            name: {
                "name": name,
                "side": "left" if name.upper().endswith("-L") else "right",
                "status": "disabled" if not self.enabled else "idle",
                "address": "",
                "packets": 0,
                "error": "",
            }
            for name in self.device_names
        }

    def start(self) -> None:
        if not self.enabled:
            return
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._thread_main, name="EmbeddedBleManager", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        loop = self._loop
        if loop is not None and loop.is_running():
            loop.call_soon_threadsafe(self._cancel_all_tasks, loop)
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    @staticmethod
    def _cancel_all_tasks(loop: asyncio.AbstractEventLoop) -> None:
        for task in asyncio.all_tasks(loop):
            task.cancel()

    def _set_device_state(self, name: str, **kwargs: Any) -> None:
        with self._lock:
            entry = self._devices.get(name)
            if entry is not None:
                entry.update(kwargs)

    def trigger_rescan(self) -> None:
        loop = self._loop
        ev = self._rescan_async
        if loop is not None and ev is not None and loop.is_running():
            loop.call_soon_threadsafe(ev.set)

    def send_command(self, target: str, command: str) -> dict[str, Any]:
        """Write a short ASCII command (e.g. 'SHOT', 'o', 'b') to a connected BLE glove."""
        cmd = command.strip()
        if not cmd:
            raise ValueError("コマンドが空です。")
        if not self.enabled:
            raise RuntimeError("BLE機能が無効になっています。")

        loop = self._loop
        if loop is None or not loop.is_running():
            raise RuntimeError("BLEマネージャーが起動していません。")

        with self._lock:
            resolved_name = None
            target_lower = target.strip().lower()
            for name, info in self._devices.items():
                if name.lower() == target_lower or info["side"] == target_lower:
                    if name in self._clients:
                        resolved_name = name
                        break
            client = self._clients.get(resolved_name) if resolved_name else None

        if client is None or resolved_name is None:
            raise RuntimeError(f"グローブ ({target}) がBLE接続されていません。")

        async def _write() -> None:
            await client.write_gatt_char(CMD_CHAR_UUID, cmd.encode("utf-8"), response=False)

        fut = asyncio.run_coroutine_threadsafe(_write(), loop)
        fut.result(timeout=3.0)
        return {"sent": True, "target": resolved_name, "command": cmd}

    def status_dict(self) -> dict[str, Any]:
        with self._lock:
            return {
                "enabled": self.enabled,
                "bleak_available": self._bleak_available,
                "devices": [dict(v) for v in self._devices.values()],
            }

    def _thread_main(self) -> None:
        try:
            import bleak  # noqa: F401
        except ImportError:
            with self._lock:
                self._bleak_available = False
                for info in self._devices.values():
                    info["status"] = "missing_bleak"
                    info["error"] = "python-bleak 未インストール (sudo pacman -S python-bleak)"
            return

        with self._lock:
            self._bleak_available = True

        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._loop = loop
        self._rescan_async = asyncio.Event()
        try:
            loop.run_until_complete(self._run_all())
        except asyncio.CancelledError:
            pass
        finally:
            try:
                pending = asyncio.all_tasks(loop)
                for t in pending:
                    t.cancel()
                if pending:
                    loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            except Exception:
                pass
            loop.close()
            self._loop = None

    async def _run_all(self) -> None:
        tasks = [asyncio.create_task(self._device_loop(name)) for name in self.device_names]
        await asyncio.gather(*tasks, return_exceptions=True)

    async def _device_loop(self, device_name: str) -> None:
        from bleak import BleakClient, BleakScanner  # type: ignore

        while not self._stop_event.is_set():
            self._set_device_state(device_name, status="scanning", error="")
            try:
                device = await BleakScanner.find_device_by_name(device_name, timeout=6.0)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self._set_device_state(device_name, status="error", error=str(exc))
                await self._sleep_or_rescan(3.0)
                continue

            if device is None:
                self._set_device_state(device_name, status="scanning")
                await self._sleep_or_rescan(1.5)
                continue

            disconnected = asyncio.Event()

            def on_disconnect(_client: Any) -> None:
                disconnected.set()

            def on_notify(_sender: Any, data: bytearray) -> None:
                try:
                    pkt = decode_ble_packet(data)
                except ValueError:
                    return
                with self._lock:
                    info = self._devices.get(device_name)
                    if info is not None:
                        info["packets"] += 1
                        info["side"] = pkt["side"]
                self.on_packet(pkt)

            self._set_device_state(device_name, status="connecting", address=getattr(device, "address", ""))
            try:
                async with BleakClient(device, disconnected_callback=on_disconnect) as client:
                    with self._lock:
                        self._clients[device_name] = client
                    self._set_device_state(
                        device_name,
                        status="connected",
                        address=getattr(device, "address", ""),
                        error="",
                    )
                    await client.start_notify(DATA_CHAR_UUID, on_notify)
                    await disconnected.wait()
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self._set_device_state(device_name, status="error", error=str(exc))
            finally:
                with self._lock:
                    self._clients.pop(device_name, None)
                if not self._stop_event.is_set():
                    self._set_device_state(device_name, status="scanning")

            await self._sleep_or_rescan(1.5)

    async def _sleep_or_rescan(self, seconds: float) -> None:
        ev = self._rescan_async
        if ev is None:
            await asyncio.sleep(seconds)
            return
        try:
            await asyncio.wait_for(ev.wait(), timeout=seconds)
            ev.clear()
        except asyncio.TimeoutError:
            pass


# ---------------------------------------------------------------------------
# Runtime Coordinator
# ---------------------------------------------------------------------------


class MapperRuntime:
    """Owns iPhone UDP, Glove UDP, embedded BLE manager, 60Hz mapper loop, and profiles."""

    def __init__(
        self,
        iphone_port: int = 9000,
        glove_port: int = 9001,
        profiles_dir: Path = DEFAULT_PROFILES_DIR,
        initial_profile: Optional[str] = None,
        initial_app_mode: str = "game",
        stale_sec: float = 0.5,
        output_mode: str = "dry-run",
        enable_ble: bool = True,
        ble_names: tuple[str, ...] = DEFAULT_BLE_NAMES,
    ) -> None:
        self.iphone_port = iphone_port
        self.glove_port = glove_port
        self.profiles_dir = Path(profiles_dir)
        self.profiles_dir.mkdir(parents=True, exist_ok=True)
        for m in ("game", "desktop"):
            (self.profiles_dir / m).mkdir(parents=True, exist_ok=True)
        self.stale_sec = stale_sec

        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._overrides: dict[str, float] = {}
        self._last_snapshot: SensorSnapshot = build_snapshot()
        self._step_ms_ema: float = 0.0
        self._step_count: int = 0
        self._output_mode = "dry-run"
        self._app_mode = "desktop" if initial_app_mode == "desktop" else "game"
        self._active_profile_by_mode: dict[str, str] = {
            "game": DEFAULT_PROFILE_NAME,
            "desktop": "desktop_default",
        }
        self._last_session_path = self.profiles_dir / "last_session.json"
        if initial_profile is None:
            self._load_last_session()
        self._active_profile_id = self._active_profile_by_mode[self._app_mode]

        # Custom hold gesture (arbitrary AND conditions) to toggle game <-> desktop mode
        self._toggle_config_path = self.profiles_dir / "mode_toggle.json"
        self._toggle_enabled = True
        self._toggle_conditions: list[Condition] = [
            Condition(channel="led.distance", op="<=", value=0.18, hysteresis=0.05)
        ]
        self._toggle_cond_states: list[bool] = [False]
        self._toggle_hold_sec = 1.2
        self._toggle_cooldown_sec = 2.5
        self._toggle_hold_start: Optional[float] = None
        self._toggle_latched = False
        self._toggle_last_fire = -1e9
        self._toggle_progress = 0.0
        self._last_mode_switch_event: Optional[dict[str, Any]] = None
        self._load_mode_toggle_config()

        profile = self._load_initial_profile(initial_profile)
        backend = DryRunInputBackend()
        self.engine = UnifiedMapperEngine(profile, backend, on_haptic=self._handle_haptic)

        self._iphone_rx = MocapReceiver(
            port=self.iphone_port,
            on_frame=lambda _f: self._wake.set(),
            drain_latest=True,
        )
        self._glove_rx = GloveUdpReceiver(
            port=self.glove_port,
            on_frame=lambda _g: self._wake.set(),
        )
        self._ble = EmbeddedBleManager(
            device_names=ble_names,
            on_packet=self.ingest_glove_dict,
            enabled=enable_ble,
        )

        if output_mode == "uinput":
            self.set_output_mode("uinput")

    def _load_last_session(self) -> None:
        if not self._last_session_path.exists():
            return
        try:
            raw = json.loads(self._last_session_path.read_text(encoding="utf-8"))
        except Exception:
            return
        mode = str(raw.get("app_mode", "")).strip().lower()
        if mode in ("game", "desktop"):
            self._app_mode = mode
        by_mode = raw.get("active_profile_by_mode")
        if isinstance(by_mode, dict):
            for m in ("game", "desktop"):
                val = by_mode.get(m)
                if isinstance(val, str) and val.strip():
                    self._active_profile_by_mode[m] = val.strip()

    def _save_last_session(self) -> None:
        payload = {
            "app_mode": self._app_mode,
            "active_profile_by_mode": dict(self._active_profile_by_mode),
        }
        try:
            self._last_session_path.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
        except Exception:
            pass

    def _mode_dir(self, mode: str) -> Path:
        if mode not in ("game", "desktop"):
            raise ValueError(f"Unsupported app mode: {mode!r}")
        d = self.profiles_dir / mode
        d.mkdir(parents=True, exist_ok=True)
        return d

    def _resolve_profile_path(self, mode: str, slug: str) -> Optional[Path]:
        in_mode = self._mode_dir(mode) / f"{slug}.json"
        if in_mode.exists():
            return in_mode
        if mode == "game":
            legacy = self.profiles_dir / f"{slug}.json"
            if legacy.exists():
                return legacy
        return None

    def _load_profile_for_mode(self, mode: str, preferred_id: Optional[str] = None) -> tuple[str, MapperProfile]:
        candidates: list[str] = []
        if preferred_id:
            candidates.append(sanitize_profile_slug(preferred_id))
        remembered = self._active_profile_by_mode.get(mode)
        if remembered:
            candidates.append(sanitize_profile_slug(remembered))
        candidates.append("desktop_default" if mode == "desktop" else DEFAULT_PROFILE_NAME)

        for slug in candidates:
            path = self._resolve_profile_path(mode, slug)
            if path is not None:
                return path.stem, MapperProfile.from_json_file(path)

        existing = sorted(self._mode_dir(mode).glob("*.json"))
        if not existing and mode == "game":
            existing = sorted(self.profiles_dir.glob("*.json"))
        if existing:
            return existing[0].stem, MapperProfile.from_json_file(existing[0])

        fallback_id = "desktop_default" if mode == "desktop" else "default"
        fallback_name = "デスクトップ新規" if mode == "desktop" else "ゲーム新規"
        return fallback_id, MapperProfile(name=fallback_name)

    def _load_initial_profile(self, initial_profile: Optional[str]) -> MapperProfile:
        if initial_profile:
            p = Path(initial_profile)
            if p.exists():
                self._active_profile_id = p.stem
                self._active_profile_by_mode[self._app_mode] = p.stem
                return MapperProfile.from_json_file(p)
            slug, prof = self._load_profile_for_mode(self._app_mode, initial_profile)
        else:
            slug, prof = self._load_profile_for_mode(self._app_mode)
        self._active_profile_id = slug
        self._active_profile_by_mode[self._app_mode] = slug
        return prof

    def start(self) -> None:
        self._stop.clear()
        self._iphone_rx.start()
        self._glove_rx.start()
        self._ble.start()
        self._thread = threading.Thread(target=self._loop, name="MapperRuntimeLoop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        self._ble.stop()
        self._iphone_rx.stop()
        self._glove_rx.stop()
        self.engine.release_all()
        try:
            self.engine.backend.close()
        except Exception:
            pass

    def ingest_glove_dict(self, obj: dict[str, Any]) -> None:
        """Directly feed a decoded BLE glove packet into the runtime without UDP overhead."""
        self._glove_rx.ingest_dict(obj)

    def _loop(self) -> None:
        # 120Hz fallback for crisp mouse axis interpolation & tap release; wakes immediately on packet arrival.
        tick_interval = 1.0 / 120.0
        while not self._stop.is_set():
            self._wake.wait(timeout=tick_interval)
            self._wake.clear()
            self.step_once()

    def _update_mode_toggle(self, snapshot: SensorSnapshot, now: float) -> Optional[str]:
        """Evaluate custom hold gesture (AND conditions) to toggle game <-> desktop mode."""
        switched_to: Optional[str] = None
        with self._lock:
            if not self._toggle_enabled or not self._toggle_conditions:
                self._toggle_hold_start = None
                self._toggle_latched = False
                self._toggle_progress = 0.0
                self._toggle_cond_states = [False] * len(self._toggle_conditions)
                return None

            if len(self._toggle_cond_states) != len(self._toggle_conditions):
                self._toggle_cond_states = [False] * len(self._toggle_conditions)

            all_match = True
            for idx, cond in enumerate(self._toggle_conditions):
                cur = evaluate_condition(cond, snapshot, self._toggle_cond_states[idx])
                self._toggle_cond_states[idx] = cur
                if not cur:
                    all_match = False

            if self._toggle_latched:
                self._toggle_hold_start = None
                self._toggle_progress = 0.0
                if not all_match:
                    self._toggle_latched = False
                return None

            if not all_match:
                self._toggle_hold_start = None
                self._toggle_progress = 0.0
                return None

            if (now - self._toggle_last_fire) < self._toggle_cooldown_sec:
                self._toggle_hold_start = None
                self._toggle_progress = 0.0
                return None

            if self._toggle_hold_start is None:
                self._toggle_hold_start = now
            held = max(0.0, now - self._toggle_hold_start)
            self._toggle_progress = min(1.0, held / max(0.2, self._toggle_hold_sec))

            if held >= self._toggle_hold_sec:
                self._toggle_latched = True
                self._toggle_last_fire = now
                self._toggle_hold_start = None
                self._toggle_progress = 0.0
                switched_to = "desktop" if self._app_mode == "game" else "game"

        if switched_to is not None:
            self.set_app_mode(switched_to, reason="gesture")
        return switched_to

    def step_once(self, now: Optional[float] = None) -> SensorSnapshot:
        """Compute one snapshot and advance the engine (also useful for deterministic tests)."""
        t0 = time.perf_counter()
        ts = time.monotonic() if now is None else now
        motion_frame = self._iphone_rx.latest(max_age_sec=self.stale_sec)
        g_right, r_shot = self._glove_rx.latest("right", max_age_sec=self.stale_sec, now=ts)
        g_left, l_shot = self._glove_rx.latest("left", max_age_sec=self.stale_sec, now=ts)

        with self._lock:
            overrides = dict(self._overrides) if self._overrides else None

        snapshot = build_snapshot(
            motion_frame=motion_frame,
            glove_right=g_right,
            glove_left=g_left,
            right_shot_latched=r_shot,
            left_shot_latched=l_shot,
            overrides=overrides,
        )
        self._update_mode_toggle(snapshot, ts)
        self.engine.update(snapshot, now=ts)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        with self._lock:
            self._last_snapshot = snapshot
            self._step_count += 1
            if self._step_ms_ema <= 0.0:
                self._step_ms_ema = elapsed_ms
            else:
                self._step_ms_ema = self._step_ms_ema * 0.85 + elapsed_ms * 0.15
        return snapshot

    # --- App Mode (game vs desktop) & Gesture Toggle ---

    def set_app_mode(self, mode: str, reason: str = "manual") -> dict[str, Any]:
        mode = mode.strip().lower()
        if mode not in ("game", "desktop"):
            raise ValueError(f"Unsupported app mode: {mode!r}")
        with self._lock:
            self._active_profile_by_mode[self._app_mode] = self._active_profile_id
            slug, profile = self._load_profile_for_mode(mode)
            self._app_mode = mode
            self._active_profile_id = slug
            self._active_profile_by_mode[mode] = slug
            self.engine.set_profile(profile)
            self._last_mode_switch_event = {
                "mode": mode,
                "reason": reason,
                "ts": round(time.time(), 3),
            }
            self._save_last_session()
        self._wake.set()
        return {
            "app_mode": self._app_mode,
            "profile": self.get_profile_dict(),
            "profiles": self.list_profiles(mode),
        }

    def _load_mode_toggle_config(self) -> None:
        if not self._toggle_config_path.exists():
            return
        try:
            raw = json.loads(self._toggle_config_path.read_text(encoding="utf-8"))
        except Exception:
            return
        if "enabled" in raw:
            self._toggle_enabled = bool(raw["enabled"])
        if "hold_sec" in raw:
            self._toggle_hold_sec = max(0.3, min(5.0, float(raw["hold_sec"])))
        if "cooldown_sec" in raw:
            self._toggle_cooldown_sec = max(0.5, min(10.0, float(raw["cooldown_sec"])))
        if isinstance(raw.get("conditions"), list):
            try:
                parsed = [Condition.from_dict(c) for c in raw["conditions"]]
                self._toggle_conditions = parsed
                self._toggle_cond_states = [False] * len(parsed)
            except Exception:
                pass

    def _save_mode_toggle_config(self) -> None:
        payload = {
            "enabled": self._toggle_enabled,
            "hold_sec": round(self._toggle_hold_sec, 2),
            "cooldown_sec": round(self._toggle_cooldown_sec, 2),
            "conditions": [c.to_dict() for c in self._toggle_conditions],
        }
        self._toggle_config_path.parent.mkdir(parents=True, exist_ok=True)
        self._toggle_config_path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )

    def configure_mode_toggle(
        self,
        enabled: Optional[bool] = None,
        distance_max: Optional[float] = None,
        hold_sec: Optional[float] = None,
        cooldown_sec: Optional[float] = None,
        conditions: Optional[list[dict[str, Any]]] = None,
    ) -> dict[str, Any]:
        with self._lock:
            if enabled is not None:
                self._toggle_enabled = bool(enabled)
            if conditions is not None:
                parsed = [Condition.from_dict(c) for c in conditions]
                self._toggle_conditions = parsed
                self._toggle_cond_states = [False] * len(parsed)
                self._toggle_latched = False
            elif distance_max is not None:
                dist_val = max(0.05, min(1.0, float(distance_max)))
                self._toggle_conditions = [
                    Condition(channel="led.distance", op="<=", value=dist_val, hysteresis=0.05)
                ]
                self._toggle_cond_states = [False]
                self._toggle_latched = False
            if hold_sec is not None:
                self._toggle_hold_sec = max(0.3, min(5.0, float(hold_sec)))
            if cooldown_sec is not None:
                self._toggle_cooldown_sec = max(0.5, min(10.0, float(cooldown_sec)))
            self._toggle_hold_start = None
            self._toggle_progress = 0.0
            self._save_mode_toggle_config()
            return self.mode_toggle_dict()

    def mode_toggle_dict(self) -> dict[str, Any]:
        with self._lock:
            return {
                "enabled": self._toggle_enabled,
                "hold_sec": round(self._toggle_hold_sec, 2),
                "cooldown_sec": round(self._toggle_cooldown_sec, 2),
                "conditions": [c.to_dict() for c in self._toggle_conditions],
                "progress": round(self._toggle_progress, 3),
                "latched": self._toggle_latched,
                "last_switch": self._last_mode_switch_event,
            }

    # --- BLE Controls ---

    def rescan_ble(self) -> dict[str, Any]:
        self._ble.trigger_rescan()
        return self._ble.status_dict()

    def send_ble_command(self, target: str, command: str) -> dict[str, Any]:
        return self._ble.send_command(target, command)

    def _handle_haptic(self, _rule_id: str, target: str) -> None:
        """Fire SHOT recoil pulse(s) asynchronously so the 120Hz mapper loop never blocks."""
        if not self._ble.enabled:
            return
        sides = ("right", "left") if target == "both" else (target,)

        def _dispatch() -> None:
            for side in sides:
                try:
                    self._ble.send_command(side, "SHOT")
                except Exception:
                    pass

        threading.Thread(target=_dispatch, name="HapticShot", daemon=True).start()

    # --- Output Mode & Safety ---

    def set_output_mode(self, mode: str) -> str:
        mode = mode.strip().lower()
        if mode not in ("dry-run", "uinput", "live"):
            raise ValueError(f"Unsupported output mode: {mode!r}")
        normalized = "uinput" if mode in ("uinput", "live") else "dry-run"
        with self._lock:
            if normalized == self._output_mode:
                return self._output_mode
            if normalized == "uinput":
                new_backend = create_native_input_backend()
            else:
                new_backend = DryRunInputBackend()
            self.engine.set_backend(new_backend)
            self._output_mode = normalized
            return self._output_mode

    def emergency_stop(self) -> None:
        with self._lock:
            self.engine.release_all()
            if self._output_mode != "dry-run":
                self.set_output_mode("dry-run")

    # --- Manual Simulator Overrides ---

    def set_overrides(self, values: dict[str, float], clear: bool = False) -> dict[str, float]:
        with self._lock:
            if clear:
                self._overrides.clear()
            for k, v in values.items():
                self._overrides[str(k)] = float(v)
            current = dict(self._overrides)
        self._wake.set()
        self.step_once()
        return current

    # --- Profile Management (strictly scoped by app_mode) ---

    def list_profiles(self, mode: Optional[str] = None) -> list[dict[str, str]]:
        target_mode = self._app_mode if mode is None else mode.strip().lower()
        if target_mode not in ("game", "desktop"):
            raise ValueError(f"Unsupported app mode: {target_mode!r}")

        seen: dict[str, dict[str, str]] = {}
        search_dirs = [self._mode_dir(target_mode)]
        if target_mode == "game":
            search_dirs.append(self.profiles_dir)

        for directory in search_dirs:
            for path in sorted(directory.glob("*.json")):
                if path.stem in ("mode_toggle", "last_session") or path.stem in seen:
                    continue
                try:
                    raw = json.loads(path.read_text(encoding="utf-8"))
                    title = str(raw.get("name") or path.stem)
                except Exception:
                    title = path.stem
                seen[path.stem] = {"id": path.stem, "name": title}
        return [seen[k] for k in sorted(seen.keys())]

    def get_profile_dict(self) -> dict[str, Any]:
        with self._lock:
            data = self.engine.profile.to_dict()
            data["profile_id"] = self._active_profile_id
            data["app_mode"] = self._app_mode
            return data

    def apply_profile_dict(self, data: dict[str, Any], persist: bool = False) -> dict[str, Any]:
        profile = MapperProfile.from_dict(data)
        with self._lock:
            self.engine.set_profile(profile)
            if persist and self._active_profile_id:
                target = self._mode_dir(self._app_mode) / f"{sanitize_profile_slug(self._active_profile_id)}.json"
                profile.save_json_file(target)
        self._wake.set()
        return self.get_profile_dict()

    def save_profile_as(self, profile_id: str, data: dict[str, Any], mode: Optional[str] = None) -> dict[str, Any]:
        slug = sanitize_profile_slug(profile_id)
        target_mode = self._app_mode if mode is None else mode.strip().lower()
        profile = MapperProfile.from_dict(data)
        target = self._mode_dir(target_mode) / f"{slug}.json"
        profile.save_json_file(target)
        with self._lock:
            if target_mode == self._app_mode:
                self._active_profile_id = slug
                self._active_profile_by_mode[target_mode] = slug
                self.engine.set_profile(profile)
                self._save_last_session()
        self._wake.set()
        return self.get_profile_dict()

    def load_profile_by_id(self, profile_id: str, mode: Optional[str] = None) -> dict[str, Any]:
        slug = sanitize_profile_slug(profile_id)
        target_mode = self._app_mode if mode is None else mode.strip().lower()
        target = self._resolve_profile_path(target_mode, slug)
        if target is None:
            raise FileNotFoundError(f"Profile not found in {target_mode} mode: {slug}")
        profile = MapperProfile.from_json_file(target)
        with self._lock:
            self._app_mode = target_mode
            self._active_profile_id = slug
            self._active_profile_by_mode[target_mode] = slug
            self.engine.set_profile(profile)
            self._save_last_session()
        self._wake.set()
        return self.get_profile_dict()

    def delete_profile_by_id(self, profile_id: str, mode: Optional[str] = None) -> None:
        slug = sanitize_profile_slug(profile_id)
        if slug in ("mode_toggle", "last_session"):
            raise ValueError(f"{slug}.json は削除できません。")
        target_mode = self._app_mode if mode is None else mode.strip().lower()
        target = self._resolve_profile_path(target_mode, slug)
        if target is None or not target.exists():
            raise FileNotFoundError(f"Profile not found in {target_mode} mode: {slug}")
        target.unlink()

    # --- Live State Snapshot for Web UI ---

    def get_state_dict(self) -> dict[str, Any]:
        with self._lock:
            snap = self._last_snapshot
            mode = self._output_mode
            app_mode = self._app_mode
            active_profile_id = self._active_profile_id
            overrides = dict(self._overrides)
            step_ms = self._step_ms_ema
        engine_state = self.engine.status_snapshot()
        rx_stats = self._iphone_rx.stats()
        return {
            "app_mode": app_mode,
            "mode_toggle": self.mode_toggle_dict(),
            "output_mode": mode,
            "active_profile_id": active_profile_id,
            "ports": {"iphone_udp": self.iphone_port, "glove_udp": self.glove_port},
            "ble": self._ble.status_dict(),
            "latency": {
                "loop_ms": round(step_ms, 3),
                "iphone_rx_hz": round(rx_stats.receive_fps, 1),
                "iphone_dropped": rx_stats.packets_dropped,
                "glove_right_hz": round(self._glove_rx.receive_hz("right", max_age_sec=self.stale_sec), 1),
                "glove_left_hz": round(self._glove_rx.receive_hz("left", max_age_sec=self.stale_sec), 1),
            },
            "sources": {
                "face_ok": snap.face_ok,
                "led_ok": snap.led_ok,
                "led_left_ok": snap.led_left_ok,
                "led_right_ok": snap.led_right_ok,
                "glove_right_ok": snap.glove_right_ok,
                "glove_left_ok": snap.glove_left_ok,
                "iphone_fps": round(snap.iphone_fps, 1),
                "glove_packets": self._glove_rx.packet_count,
                "simulator_active": bool(overrides),
            },
            "values": {k: round(v, 3) for k, v in snap.values.items()},
            "overrides": overrides,
            "engine": engine_state,
        }


# ---------------------------------------------------------------------------
# HTTP API Server
# ---------------------------------------------------------------------------


def make_handler(
    runtime: MapperRuntime,
    ui_path: Path = WEB_UI_PATH,
    on_shutdown: Optional[Callable[[], None]] = None,
) -> type[BaseHTTPRequestHandler]:
    class MapperHTTPHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            obj = json.loads(raw.decode("utf-8"))
            if not isinstance(obj, dict):
                raise ValueError("JSON body must be an object.")
            return obj

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path

            if path == "/favicon.ico":
                self.send_response(HTTPStatus.NO_CONTENT)
                self.send_header("Content-Length", "0")
                self.end_headers()
                return

            if path in ("/", "/index.html"):
                if not ui_path.exists():
                    self._send_json({"error": "UI file not found"}, HTTPStatus.NOT_FOUND)
                    return
                html = ui_path.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return

            if path == "/api/channels":
                self._send_json(
                    {
                        "channels": list(CHANNEL_SPECS),
                        "outputs": list(ALL_OUTPUT_NAMES),
                        "ip_candidates": format_ip_candidates(),
                    }
                )
                return

            if path == "/api/state":
                self._send_json(runtime.get_state_dict())
                return

            if path == "/api/profile":
                self._send_json(runtime.get_profile_dict())
                return

            if path == "/api/profiles":
                prof = runtime.get_profile_dict()
                self._send_json(
                    {
                        "app_mode": prof.get("app_mode", "game"),
                        "active": prof.get("profile_id"),
                        "profiles": runtime.list_profiles(),
                    }
                )
                return

            self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)

        def do_PUT(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/api/profile":
                try:
                    body = self._read_json_body()
                    persist = bool(body.get("persist", False))
                    updated = runtime.apply_profile_dict(body, persist=persist)
                    self._send_json(updated)
                except Exception as exc:
                    self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return

            self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path

            try:
                body = self._read_json_body()
            except Exception as exc:
                self._send_json({"error": f"Invalid JSON: {exc}"}, HTTPStatus.BAD_REQUEST)
                return

            try:
                if path == "/api/profiles/save":
                    profile_id = str(body.get("profile_id") or body.get("name") or "")
                    profile_data = body.get("profile") if isinstance(body.get("profile"), dict) else body
                    saved = runtime.save_profile_as(profile_id, profile_data)
                    self._send_json({"saved": saved, "profiles": runtime.list_profiles()})
                    return

                if path == "/api/profiles/load":
                    profile_id = str(body.get("profile_id") or "")
                    loaded = runtime.load_profile_by_id(profile_id)
                    self._send_json(loaded)
                    return

                if path == "/api/app-mode":
                    mode = str(body.get("mode") or "game")
                    result = runtime.set_app_mode(mode, reason="manual")
                    self._send_json(result)
                    return

                if path == "/api/mode-toggle":
                    cfg = runtime.configure_mode_toggle(
                        enabled=body.get("enabled"),
                        distance_max=body.get("distance_max"),
                        hold_sec=body.get("hold_sec"),
                        cooldown_sec=body.get("cooldown_sec"),
                        conditions=body.get("conditions"),
                    )
                    self._send_json({"mode_toggle": cfg})
                    return

                if path == "/api/output-mode":
                    mode = str(body.get("mode") or "dry-run")
                    active_mode = runtime.set_output_mode(mode)
                    self._send_json({"output_mode": active_mode})
                    return

                if path == "/api/emergency-stop":
                    runtime.emergency_stop()
                    self._send_json({"output_mode": "dry-run", "stopped": True})
                    return

                if path == "/api/ble/rescan":
                    ble_status = runtime.rescan_ble()
                    self._send_json({"ble": ble_status})
                    return

                if path == "/api/ble/command":
                    target = str(body.get("target") or "right")
                    command = str(body.get("command") or "")
                    result = runtime.send_ble_command(target, command)
                    self._send_json(result)
                    return

                if path == "/api/shutdown":
                    runtime.emergency_stop()
                    self._send_json({"shutting_down": True})
                    if on_shutdown is not None:
                        threading.Thread(target=on_shutdown, daemon=True).start()
                    return

                if path == "/api/inject":
                    clear = bool(body.get("clear", False))
                    raw_vals = body.get("values") or {}
                    if not isinstance(raw_vals, dict):
                        raise ValueError("values must be an object")
                    overrides = runtime.set_overrides(raw_vals, clear=clear)
                    self._send_json({"overrides": overrides, "state": runtime.get_state_dict()})
                    return
            except FileNotFoundError as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.NOT_FOUND)
                return
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return

            self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)

        def do_DELETE(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path.startswith("/api/profiles/"):
                profile_id = unquote(parsed.path.removeprefix("/api/profiles/"))
                try:
                    runtime.delete_profile_by_id(profile_id)
                    self._send_json({"deleted": profile_id, "profiles": runtime.list_profiles()})
                except FileNotFoundError as exc:
                    self._send_json({"error": str(exc)}, HTTPStatus.NOT_FOUND)
                except Exception as exc:
                    self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return

            self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)

    return MapperHTTPHandler


def create_server(
    runtime: MapperRuntime,
    web_host: str = "127.0.0.1",
    web_port: int = 8765,
    on_shutdown: Optional[Callable[[], None]] = None,
) -> ThreadingHTTPServer:
    server_ref: list[Optional[ThreadingHTTPServer]] = [None]

    def _trigger_shutdown() -> None:
        if on_shutdown is not None:
            on_shutdown()
        srv = server_ref[0]
        if srv is not None:
            time.sleep(0.08)
            srv.shutdown()

    handler_cls = make_handler(runtime, on_shutdown=_trigger_shutdown)
    server = ThreadingHTTPServer((web_host, web_port), handler_cls)
    server.daemon_threads = True
    server_ref[0] = server
    return server


def main() -> None:
    parser = argparse.ArgumentParser(
        description="MocapStreamer All-in-One Key & Mouse Mapper App (BLE + UDP + UI)"
    )
    parser.add_argument("--web-host", default="127.0.0.1", help="Web UI bind host (default: 127.0.0.1)")
    parser.add_argument("--web-port", type=int, default=8765, help="Web UI port (default: 8765)")
    parser.add_argument("--iphone-port", type=int, default=9000, help="iPhone UDP port (default: 9000)")
    parser.add_argument("--glove-port", type=int, default=9001, help="External glove UDP port (default: 9001)")
    parser.add_argument(
        "--ble-names",
        default=",".join(DEFAULT_BLE_NAMES),
        help="Comma-separated BLE glove names to auto-connect (default: MocapGlove-R,MocapGlove-L)",
    )
    parser.add_argument(
        "--no-ble",
        action="store_true",
        help="Disable embedded BLE auto-connection (use UDP 9001 only)",
    )
    parser.add_argument(
        "--no-browser",
        action="store_true",
        help="Do not automatically open the app window on startup",
    )
    parser.add_argument("--profile", default=None, help="Initial profile ID or JSON path")
    parser.add_argument(
        "--mode",
        choices=("dry-run", "uinput"),
        default="dry-run",
        help="Initial output mode (default: dry-run)",
    )
    args = parser.parse_args()

    url = f"http://{args.web_host}:{args.web_port}"

    # Single-instance check: if already running, just reopen the UI window and exit cleanly.
    if is_server_running(url):
        if not args.no_browser:
            open_app_window(url)
        print(f"[INFO] MocapStreamer Mapper is already running at {url}. Opened window.")
        return

    ble_names = tuple(n.strip() for n in args.ble_names.split(",") if n.strip())
    runtime = MapperRuntime(
        iphone_port=args.iphone_port,
        glove_port=args.glove_port,
        initial_profile=args.profile,
        output_mode=args.mode,
        enable_ble=not args.no_ble,
        ble_names=ble_names,
    )
    runtime.start()
    server = create_server(runtime, args.web_host, args.web_port)

    print("=" * 72)
    print(" MocapStreamer All-in-One Key & Mouse Mapper")
    print(f" App UI    : {url}")
    print(f" BLE Auto  : {'OFF' if args.no_ble else ', '.join(ble_names)}")
    print(f" iPhone UDP: 0.0.0.0:{args.iphone_port}")
    print(f" Glove UDP : 0.0.0.0:{args.glove_port} (external optional)")
    print(f" Mode      : {args.mode}")
    print(" iPhone入力用IP候補:")
    print(format_ip_candidates())
    print("=" * 72)

    if not args.no_browser:
        threading.Timer(0.25, lambda: open_app_window(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[EXIT] Stopping server and releasing keys...")
    finally:
        server.server_close()
        runtime.stop()


if __name__ == "__main__":
    main()
