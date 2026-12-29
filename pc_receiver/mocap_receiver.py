#!/usr/bin/env python3
"""
Lightweight UDP JSON receiver for the MocapStreamer iOS app.

Usage (CLI live monitor):
    python3 mocap_receiver.py --port 9000

Usage (Import in your Python game):
    from mocap_receiver import MocapReceiver

    with MocapReceiver(port=9000) as receiver:
        while game_running:
            frame = receiver.latest()
            if frame is not None:
                if frame.face.detected:
                    yaw = frame.face.yaw
                right = frame.hand("right")
                if right and right.pinch > 0.7:
                    fire_weapon()
"""

from __future__ import annotations

import argparse
import json
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional


@dataclass(frozen=True, slots=True)
class FaceData:
    detected: bool = False
    yaw: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    x: float = 0.5
    y: float = 0.5
    size: float = 0.0
    conf: float = 0.0

    @classmethod
    def from_dict(cls, data: dict) -> "FaceData":
        return cls(
            detected=bool(data.get("detected", False)),
            yaw=float(data.get("yaw", 0.0)),
            pitch=float(data.get("pitch", 0.0)),
            roll=float(data.get("roll", 0.0)),
            x=float(data.get("x", 0.5)),
            y=float(data.get("y", 0.5)),
            size=float(data.get("size", 0.0)),
            conf=float(data.get("conf", 0.0)),
        )


@dataclass(frozen=True, slots=True)
class HandData:
    side: str
    x: float
    y: float
    wrist_x: float
    wrist_y: float
    size: float
    pinch: float
    openness: float
    conf: float

    @classmethod
    def from_dict(cls, data: dict) -> "HandData":
        return cls(
            side=str(data.get("side", "unknown")),
            x=float(data.get("x", 0.5)),
            y=float(data.get("y", 0.5)),
            wrist_x=float(data.get("wrist_x", 0.5)),
            wrist_y=float(data.get("wrist_y", 0.5)),
            size=float(data.get("size", 0.0)),
            pinch=float(data.get("pinch", 0.0)),
            openness=float(data.get("openness", 0.0)),
            conf=float(data.get("conf", 0.0)),
        )


@dataclass(frozen=True, slots=True)
class MotionFrame:
    version: int
    seq: int
    ts: float
    camera_fps: float
    face: FaceData
    hands: tuple[HandData, ...] = field(default_factory=tuple)
    received_at: float = 0.0
    sender: tuple[str, int] = ("", 0)

    def hand(self, side: str) -> Optional[HandData]:
        """Return the first hand matching 'left' or 'right'."""
        for h in self.hands:
            if h.side == side or h.side.startswith(f"{side}_"):
                return h
        return None

    @classmethod
    def from_json_bytes(
        cls,
        raw: bytes,
        received_at: Optional[float] = None,
        sender: tuple[str, int] = ("", 0),
    ) -> "MotionFrame":
        obj = json.loads(raw.decode("utf-8"))
        face = FaceData.from_dict(obj.get("face") or {})
        hands = tuple(HandData.from_dict(h) for h in (obj.get("hands") or []))
        return cls(
            version=int(obj.get("v", 1)),
            seq=int(obj.get("seq", 0)),
            ts=float(obj.get("ts", 0.0)),
            camera_fps=float(obj.get("fps", 0.0)),
            face=face,
            hands=hands,
            received_at=time.monotonic() if received_at is None else received_at,
            sender=sender,
        )


@dataclass(frozen=True, slots=True)
class ReceiverStats:
    packets_received: int = 0
    packets_dropped: int = 0
    malformed_packets: int = 0
    receive_fps: float = 0.0
    last_sender: Optional[str] = None


class MocapReceiver:
    """
    Non-blocking background UDP listener that always exposes the latest MotionFrame
    for lock-free-feeling polling from a game loop, or via an optional callback.
    """

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 9000,
        on_frame: Optional[Callable[[MotionFrame], None]] = None,
        buffer_size: int = 4096,
        drain_latest: bool = False,
    ) -> None:
        self.host = host
        self.port = port
        self._on_frame = on_frame
        self._buffer_size = buffer_size
        self._drain_latest = drain_latest

        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._lock = threading.Lock()

        self._latest_frame: Optional[MotionFrame] = None
        self._last_seq: int = -1
        self._packets_received: int = 0
        self._packets_dropped: int = 0
        self._malformed_packets: int = 0
        self._receive_fps: float = 0.0
        self._last_sender: Optional[str] = None

    @property
    def bound_port(self) -> int:
        if self._sock is None:
            return self.port
        return int(self._sock.getsockname()[1])

    def start(self) -> "MocapReceiver":
        if self._thread is not None and self._thread.is_alive():
            return self

        self._stop_event.clear()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # Small receive buffer prevents stale packet queueing if the PC stalls briefly
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
        except OSError:
            pass
        sock.bind((self.host, self.port))
        sock.settimeout(0.2)
        self._sock = sock

        self._thread = threading.Thread(
            target=self._recv_loop,
            name="MocapReceiverUDP",
            daemon=True,
        )
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def __enter__(self) -> "MocapReceiver":
        return self.start()

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.stop()

    def latest(self, max_age_sec: Optional[float] = None) -> Optional[MotionFrame]:
        """Return the most recent MotionFrame (or None if none / older than max_age_sec)."""
        with self._lock:
            frame = self._latest_frame
        if frame is None:
            return None
        if max_age_sec is not None and (time.monotonic() - frame.received_at) > max_age_sec:
            return None
        return frame

    def stats(self) -> ReceiverStats:
        with self._lock:
            return ReceiverStats(
                packets_received=self._packets_received,
                packets_dropped=self._packets_dropped,
                malformed_packets=self._malformed_packets,
                receive_fps=self._receive_fps,
                last_sender=self._last_sender,
            )

    def _recv_loop(self) -> None:
        assert self._sock is not None
        window_count = 0
        window_start = time.monotonic()

        while not self._stop_event.is_set():
            try:
                raw, addr = self._sock.recvfrom(self._buffer_size)
            except socket.timeout:
                now = time.monotonic()
                if now - window_start >= 1.0:
                    with self._lock:
                        self._receive_fps = 0.0
                    window_count = 0
                    window_start = now
                continue
            except OSError:
                break

            now = time.monotonic()
            packets: list[tuple[bytes, tuple[str, int]]] = [(raw, addr)]
            if self._drain_latest:
                self._sock.setblocking(False)
                try:
                    for _ in range(32):
                        try:
                            more_raw, more_addr = self._sock.recvfrom(self._buffer_size)
                            packets.append((more_raw, more_addr))
                        except BlockingIOError:
                            break
                        except OSError:
                            break
                finally:
                    try:
                        self._sock.settimeout(0.2)
                    except OSError:
                        pass

            latest_accepted: Optional[MotionFrame] = None
            for pkt_raw, pkt_addr in packets:
                try:
                    frame = MotionFrame.from_json_bytes(pkt_raw, received_at=now, sender=pkt_addr)
                except (UnicodeDecodeError, json.JSONDecodeError, TypeError, ValueError):
                    with self._lock:
                        self._malformed_packets += 1
                    continue

                window_count += 1
                elapsed = now - window_start
                new_fps: Optional[float] = None
                if elapsed >= 0.5:
                    new_fps = window_count / elapsed
                    window_count = 0
                    window_start = now

                accepted = False
                with self._lock:
                    # Handle stream restart (seq wraps back near 1) vs out-of-order stale UDP packet
                    if self._last_seq < 0 or frame.seq > self._last_seq or (self._last_seq - frame.seq) > 100:
                        if self._last_seq >= 0 and frame.seq > self._last_seq + 1:
                            self._packets_dropped += frame.seq - self._last_seq - 1
                        self._last_seq = frame.seq
                        self._latest_frame = frame
                        accepted = True

                    self._packets_received += 1
                    self._last_sender = f"{pkt_addr[0]}:{pkt_addr[1]}"
                    if new_fps is not None:
                        self._receive_fps = new_fps

                if accepted:
                    latest_accepted = frame
                    if not self._drain_latest and self._on_frame is not None:
                        self._on_frame(frame)

            if self._drain_latest and latest_accepted is not None and self._on_frame is not None:
                self._on_frame(latest_accepted)


def list_local_ips() -> list[tuple[str, str]]:
    """Return candidate (ip, hint) tuples for LAN and iPhone USB tethering."""
    found: list[str] = []
    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, family=socket.AF_INET):
            ip = str(info[4][0])
            if not ip.startswith("127.") and ip not in found:
                found.append(ip)
    except OSError:
        pass

    primary = get_local_ip()
    if primary != "127.0.0.1" and primary not in found:
        found.insert(0, primary)

    result: list[tuple[str, str]] = []
    for ip in found:
        if ip.startswith("172.20.10."):
            result.append((ip, "USBテザリング (iPhone有線・推奨)"))
        elif ip == primary:
            result.append((ip, "メインLAN/Wi-Fi"))
        else:
            result.append((ip, "その他インターフェース"))
    return result or [("127.0.0.1", "ローカル")]


def get_local_ip() -> str:
    """Best-effort detection of this PC's LAN IP address to enter in the iPhone app."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return str(s.getsockname()[0])
    except OSError:
        return "127.0.0.1"


def format_ip_candidates() -> str:
    """Format candidate IP addresses for terminal display."""
    return "\n".join(f"   - {ip:<15}  [{hint}]" for ip, hint in list_local_ips())


def run_cli_monitor(host: str, port: int, refresh_hz: float) -> None:
    print("=" * 68)
    print(" MocapStreamer PC UDP Receiver (Python)")
    print(f" Listening on  : {host}:{port}")
    print(" iPhone入力用IP候補:")
    print(format_ip_candidates())
    print(" Press Ctrl+C to stop")
    print("=" * 68)

    interval = 1.0 / max(1.0, refresh_hz)
    with MocapReceiver(host=host, port=port) as rx:
        try:
            while True:
                frame = rx.latest(max_age_sec=1.5)
                st = rx.stats()
                if frame is None:
                    line = (
                        f"\r[待機中] rx={st.receive_fps:5.1f}Hz | "
                        f"pkts={st.packets_received} | drop={st.packets_dropped}   "
                    )
                else:
                    f = frame.face
                    face_str = (
                        f"Face(Y:{f.yaw:+5.1f} P:{f.pitch:+5.1f} R:{f.roll:+5.1f} "
                        f"pos:{f.x:.2f},{f.y:.2f})"
                        if f.detected
                        else "Face(---)"
                    )
                    if frame.hands:
                        hands_str = " ".join(
                            f"{h.side[0].upper()}({h.x:.2f},{h.y:.2f} pin:{h.pinch:.2f} opn:{h.openness:.2f})"
                            for h in frame.hands
                        )
                    else:
                        hands_str = "Hands(---)"
                    line = (
                        f"\r[受信 {st.receive_fps:4.1f}Hz / cam {frame.camera_fps:4.1f}Hz | "
                        f"drop:{st.packets_dropped}] {face_str} | {hands_str}   "
                    )
                print(line, end="", flush=True)
                time.sleep(interval)
        except KeyboardInterrupt:
            print("\nStopped.")


def main() -> None:
    parser = argparse.ArgumentParser(description="MocapStreamer UDP JSON receiver")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=9000, help="UDP port (default: 9000)")
    parser.add_argument("--hz", type=float, default=20.0, help="Terminal display refresh Hz")
    args = parser.parse_args()
    run_cli_monitor(args.host, args.port, args.hz)


if __name__ == "__main__":
    main()
