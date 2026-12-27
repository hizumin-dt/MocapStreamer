#!/usr/bin/env python3
"""
MocapStreamer Custom Key & Mouse Mapper Web Application.

Runs a lightweight local web server (default: http://127.0.0.1:8765) using only the
Python standard library alongside the real-time 60Hz sensor fusion & uinput engine.

Inputs:
- iPhone MocapStreamer UDP (default port 9000): face orientation + green LED position
- XIAO nRF52840 Sense BLE-to-UDP bridge (default port 9001): left & right glove fingers + IMU

Usage:
    cd pc_receiver
    python3 mapper_app.py
    # Then open http://127.0.0.1:8765 in your browser
"""

from __future__ import annotations

import argparse
import json
import re
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional
from urllib.parse import unquote, urlparse

from mapper_engine import (
    ALL_OUTPUT_NAMES,
    CHANNEL_SPECS,
    DryRunInputBackend,
    GloveUdpReceiver,
    MapperProfile,
    SensorSnapshot,
    UInputMouseKeyboardBackend,
    UnifiedMapperEngine,
    build_snapshot,
)
from mocap_receiver import MocapReceiver, format_ip_candidates

BASE_DIR = Path(__file__).resolve().parent
WEB_UI_PATH = BASE_DIR / "web_ui" / "index.html"
DEFAULT_PROFILES_DIR = BASE_DIR / "profiles" / "mapper"
DEFAULT_PROFILE_NAME = "fps_glove_led"


def sanitize_profile_slug(name: str) -> str:
    """Convert a user-supplied profile name into a safe filename stem."""
    cleaned = re.sub(r"[^\w\-]+", "_", name.strip(), flags=re.UNICODE).strip("_")
    if not cleaned:
        raise ValueError("プロファイル名が空です。")
    if len(cleaned) > 64:
        cleaned = cleaned[:64]
    return cleaned


class MapperRuntime:
    """Owns UDP receivers, the 60Hz UnifiedMapperEngine loop, and profile storage."""

    def __init__(
        self,
        iphone_port: int = 9000,
        glove_port: int = 9001,
        profiles_dir: Path = DEFAULT_PROFILES_DIR,
        initial_profile: Optional[str] = None,
        stale_sec: float = 0.5,
        output_mode: str = "dry-run",
    ) -> None:
        self.iphone_port = iphone_port
        self.glove_port = glove_port
        self.profiles_dir = Path(profiles_dir)
        self.profiles_dir.mkdir(parents=True, exist_ok=True)
        self.stale_sec = stale_sec

        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._overrides: dict[str, float] = {}
        self._last_snapshot: SensorSnapshot = build_snapshot()
        self._output_mode = "dry-run"
        self._active_profile_id = DEFAULT_PROFILE_NAME

        profile = self._load_initial_profile(initial_profile)
        backend = DryRunInputBackend()
        self.engine = UnifiedMapperEngine(profile, backend)

        self._iphone_rx = MocapReceiver(
            port=self.iphone_port,
            on_frame=lambda _f: self._wake.set(),
        )
        self._glove_rx = GloveUdpReceiver(
            port=self.glove_port,
            on_frame=lambda _g: self._wake.set(),
        )

        if output_mode == "uinput":
            self.set_output_mode("uinput")

    def _load_initial_profile(self, initial_profile: Optional[str]) -> MapperProfile:
        if initial_profile:
            p = Path(initial_profile)
            if p.exists():
                self._active_profile_id = p.stem
                return MapperProfile.from_json_file(p)
            candidate = self.profiles_dir / f"{sanitize_profile_slug(initial_profile)}.json"
            if candidate.exists():
                self._active_profile_id = candidate.stem
                return MapperProfile.from_json_file(candidate)

        default_file = self.profiles_dir / f"{DEFAULT_PROFILE_NAME}.json"
        if default_file.exists():
            self._active_profile_id = default_file.stem
            return MapperProfile.from_json_file(default_file)

        existing = sorted(self.profiles_dir.glob("*.json"))
        if existing:
            self._active_profile_id = existing[0].stem
            return MapperProfile.from_json_file(existing[0])

        self._active_profile_id = "default"
        return MapperProfile(name="新規プロファイル")

    def start(self) -> None:
        self._stop.clear()
        self._iphone_rx.start()
        self._glove_rx.start()
        self._thread = threading.Thread(target=self._loop, name="MapperRuntimeLoop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        self._iphone_rx.stop()
        self._glove_rx.stop()
        self.engine.release_all()
        try:
            self.engine.backend.close()
        except Exception:
            pass

    def _loop(self) -> None:
        tick_interval = 1.0 / 60.0
        while not self._stop.is_set():
            self._wake.wait(timeout=tick_interval)
            self._wake.clear()
            self.step_once()

    def step_once(self) -> SensorSnapshot:
        """Compute one snapshot and advance the engine (also useful for deterministic tests)."""
        now = time.monotonic()
        motion_frame = self._iphone_rx.latest(max_age_sec=self.stale_sec)
        g_right, r_shot = self._glove_rx.latest("right", max_age_sec=self.stale_sec, now=now)
        g_left, l_shot = self._glove_rx.latest("left", max_age_sec=self.stale_sec, now=now)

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
        self.engine.update(snapshot, now=now)
        with self._lock:
            self._last_snapshot = snapshot
        return snapshot

    # --- Output Mode & Safety ---

    def set_output_mode(self, mode: str) -> str:
        mode = mode.strip().lower()
        if mode not in ("dry-run", "uinput"):
            raise ValueError(f"Unsupported output mode: {mode!r}")
        with self._lock:
            if mode == self._output_mode:
                return self._output_mode
            if mode == "uinput":
                new_backend = UInputMouseKeyboardBackend()
            else:
                new_backend = DryRunInputBackend()
            self.engine.set_backend(new_backend)
            self._output_mode = mode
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

    # --- Profile Management ---

    def list_profiles(self) -> list[dict[str, str]]:
        items: list[dict[str, str]] = []
        for path in sorted(self.profiles_dir.glob("*.json")):
            try:
                raw = json.loads(path.read_text(encoding="utf-8"))
                title = str(raw.get("name") or path.stem)
            except Exception:
                title = path.stem
            items.append({"id": path.stem, "name": title})
        return items

    def get_profile_dict(self) -> dict[str, Any]:
        with self._lock:
            data = self.engine.profile.to_dict()
            data["profile_id"] = self._active_profile_id
            return data

    def apply_profile_dict(self, data: dict[str, Any], persist: bool = False) -> dict[str, Any]:
        profile = MapperProfile.from_dict(data)
        with self._lock:
            self.engine.set_profile(profile)
            if persist and self._active_profile_id:
                target = self.profiles_dir / f"{sanitize_profile_slug(self._active_profile_id)}.json"
                profile.save_json_file(target)
        self._wake.set()
        return self.get_profile_dict()

    def save_profile_as(self, profile_id: str, data: dict[str, Any]) -> dict[str, Any]:
        slug = sanitize_profile_slug(profile_id)
        profile = MapperProfile.from_dict(data)
        target = self.profiles_dir / f"{slug}.json"
        profile.save_json_file(target)
        with self._lock:
            self._active_profile_id = slug
            self.engine.set_profile(profile)
        self._wake.set()
        return self.get_profile_dict()

    def load_profile_by_id(self, profile_id: str) -> dict[str, Any]:
        slug = sanitize_profile_slug(profile_id)
        target = self.profiles_dir / f"{slug}.json"
        if not target.exists():
            raise FileNotFoundError(f"Profile not found: {slug}")
        profile = MapperProfile.from_json_file(target)
        with self._lock:
            self._active_profile_id = slug
            self.engine.set_profile(profile)
        self._wake.set()
        return self.get_profile_dict()

    def delete_profile_by_id(self, profile_id: str) -> None:
        slug = sanitize_profile_slug(profile_id)
        target = self.profiles_dir / f"{slug}.json"
        if not target.exists():
            raise FileNotFoundError(f"Profile not found: {slug}")
        target.unlink()

    # --- Live State Snapshot for Web UI ---

    def get_state_dict(self) -> dict[str, Any]:
        with self._lock:
            snap = self._last_snapshot
            mode = self._output_mode
            active_profile_id = self._active_profile_id
            overrides = dict(self._overrides)
        engine_state = self.engine.status_snapshot()
        return {
            "output_mode": mode,
            "active_profile_id": active_profile_id,
            "ports": {"iphone_udp": self.iphone_port, "glove_udp": self.glove_port},
            "sources": {
                "face_ok": snap.face_ok,
                "led_ok": snap.led_ok,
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


def make_handler(runtime: MapperRuntime, ui_path: Path = WEB_UI_PATH) -> type[BaseHTTPRequestHandler]:
    class MapperHTTPHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            # Suppress noisy per-poll access logs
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
                self._send_json(
                    {
                        "active": runtime.get_profile_dict().get("profile_id"),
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

                if path == "/api/output-mode":
                    mode = str(body.get("mode") or "dry-run")
                    active_mode = runtime.set_output_mode(mode)
                    self._send_json({"output_mode": active_mode})
                    return

                if path == "/api/emergency-stop":
                    runtime.emergency_stop()
                    self._send_json({"output_mode": "dry-run", "stopped": True})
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
) -> ThreadingHTTPServer:
    handler_cls = make_handler(runtime)
    server = ThreadingHTTPServer((web_host, web_port), handler_cls)
    server.daemon_threads = True
    return server


def main() -> None:
    parser = argparse.ArgumentParser(
        description="MocapStreamer Custom Key & Mouse Mapper Web App"
    )
    parser.add_argument("--web-host", default="127.0.0.1", help="Web UI bind host (default: 127.0.0.1)")
    parser.add_argument("--web-port", type=int, default=8765, help="Web UI port (default: 8765)")
    parser.add_argument("--iphone-port", type=int, default=9000, help="iPhone UDP port (default: 9000)")
    parser.add_argument("--glove-port", type=int, default=9001, help="Glove UDP port (default: 9001)")
    parser.add_argument("--profile", default=None, help="Initial profile ID or JSON path")
    parser.add_argument(
        "--mode",
        choices=("dry-run", "uinput"),
        default="dry-run",
        help="Initial output mode (default: dry-run)",
    )
    args = parser.parse_args()

    runtime = MapperRuntime(
        iphone_port=args.iphone_port,
        glove_port=args.glove_port,
        initial_profile=args.profile,
        output_mode=args.mode,
    )
    runtime.start()
    server = create_server(runtime, args.web_host, args.web_port)

    print("=" * 72)
    print(" MocapStreamer Custom Key & Mouse Mapper")
    print(f" Web UI    : http://{args.web_host}:{args.web_port}")
    print(f" iPhone UDP: 0.0.0.0:{args.iphone_port}")
    print(f" Glove UDP : 0.0.0.0:{args.glove_port}")
    print(f" Mode      : {args.mode} (画面上でいつでも切替可能)")
    print(" iPhone入力用IP候補:")
    print(format_ip_candidates())
    print(" Ctrl+C で停止")
    print("=" * 72)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[EXIT] Stopping server and releasing keys...")
    finally:
        server.shutdown()
        server.server_close()
        runtime.stop()


if __name__ == "__main__":
    main()
