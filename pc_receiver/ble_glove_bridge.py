#!/usr/bin/env python3
"""
BLE-to-UDP bridge for XIAO nRF52840 Sense data gloves (MocapGlove-R / MocapGlove-L).

Receives 15-byte little-endian BLE notifications (<BB5HBh) at ~60Hz and forwards
calibrated finger data as compact JSON over UDP (default: 127.0.0.1:9001).

Requirements (Arch Linux):
    sudo pacman -S python-bleak
    # or: pip install bleak

Usage:
    # Right glove (default)
    python3 ble_glove_bridge.py

    # Both gloves simultaneously
    python3 ble_glove_bridge.py --name MocapGlove-R,MocapGlove-L --verbose

    # Custom UDP target
    python3 ble_glove_bridge.py --host 127.0.0.1 --udp-port 9001
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import socket
import struct
import sys
from typing import Any

SERVICE_UUID = "19b10000-e8f2-537e-4f6c-d104768a1214"
DATA_CHAR_UUID = "19b10001-e8f2-537e-4f6c-d104768a1214"
CMD_CHAR_UUID = "19b10002-e8f2-537e-4f6c-d104768a1214"

PACKET_STRUCT = struct.Struct("<BB5HBh")
PACKET_SIZE = PACKET_STRUCT.size  # 15 bytes (legacy without IMU)
PACKET_IMU_STRUCT = struct.Struct("<BB5HBh6h")
PACKET_IMU_SIZE = PACKET_IMU_STRUCT.size  # 27 bytes (with accel + gyro)
FLAG_SHOT = 0x01
FLAG_IMU_OK = 0x02
FINGER_NAMES = ("thumb", "index", "middle", "ring", "pinky")


def decode_ble_packet(data: bytes | bytearray) -> dict[str, Any]:
    """Decode a 15-byte or 27-byte BLE glove notification into a JSON-serializable dict."""
    if len(data) == PACKET_IMU_SIZE:
        (
            side_id,
            seq,
            f0,
            f1,
            f2,
            f3,
            f4,
            flags,
            motor,
            ax_mg,
            ay_mg,
            az_mg,
            gx_d10,
            gy_d10,
            gz_d10,
        ) = PACKET_IMU_STRUCT.unpack(data)
        ax = round(ax_mg / 1000.0, 3)
        ay = round(ay_mg / 1000.0, 3)
        az = round(az_mg / 1000.0, 3)
        gx = round(gx_d10 / 10.0, 1)
        gy = round(gy_d10 / 10.0, 1)
        gz = round(gz_d10 / 10.0, 1)
        imu = {
            "ok": bool(flags & FLAG_IMU_OK),
            "ax": ax,
            "ay": ay,
            "az": az,
            "accel_mag": round(math.sqrt(ax * ax + ay * ay + az * az), 3),
            "gx": gx,
            "gy": gy,
            "gz": gz,
            "gyro_mag": round(math.sqrt(gx * gx + gy * gy + gz * gz), 1),
        }
    elif len(data) == PACKET_SIZE:
        side_id, seq, f0, f1, f2, f3, f4, flags, motor = PACKET_STRUCT.unpack(data)
        imu = {
            "ok": False,
            "ax": 0.0,
            "ay": 0.0,
            "az": 0.0,
            "accel_mag": 0.0,
            "gx": 0.0,
            "gy": 0.0,
            "gz": 0.0,
            "gyro_mag": 0.0,
        }
    else:
        raise ValueError(
            f"Expected {PACKET_SIZE} or {PACKET_IMU_SIZE} bytes, got {len(data)}"
        )

    raw_fingers = (f0, f1, f2, f3, f4)
    fingers = {
        name: round(max(0, min(1000, val)) / 1000.0, 3)
        for name, val in zip(FINGER_NAMES, raw_fingers)
    }

    return {
        "side": "left" if side_id == 1 else "right",
        "seq": int(seq),
        "fingers": fingers,
        "imu": imu,
        "shot": bool(flags & FLAG_SHOT),
        "motor": int(motor),
    }


def encode_udp_json(packet: dict[str, Any]) -> bytes:
    """Serialize a decoded glove dict into compact UTF-8 JSON bytes."""
    return json.dumps(packet, separators=(",", ":")).encode("utf-8")


class UdpForwarder:
    """Thin UDP sender for forwarding glove JSON packets."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send_dict(self, payload: dict[str, Any]) -> bytes:
        raw = encode_udp_json(payload)
        self._sock.sendto(raw, (self.host, self.port))
        return raw

    def close(self) -> None:
        self._sock.close()


async def run_device_loop(
    device_name: str,
    forwarder: UdpForwarder,
    verbose: bool,
    retry_sec: float = 2.0,
) -> None:
    """Continuously scan, connect, notify, and reconnect to one BLE glove."""
    try:
        from bleak import BleakClient, BleakScanner  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "bleak がインストールされていません。\n"
            "Arch Linux: `sudo pacman -S python-bleak` または `pip install bleak`"
        ) from exc

    while True:
        print(f"[BLE] Searching for {device_name}...")
        device = await BleakScanner.find_device_by_name(device_name, timeout=10.0)
        if device is None:
            await asyncio.sleep(retry_sec)
            continue

        disconnected = asyncio.Event()

        def on_disconnect(_client: Any) -> None:
            print(f"[BLE] Disconnected from {device_name}")
            disconnected.set()

        def on_notify(_sender: Any, data: bytearray) -> None:
            try:
                packet = decode_ble_packet(data)
            except ValueError as err:
                print(f"[BLE] Bad packet from {device_name}: {err}", file=sys.stderr)
                return

            raw = forwarder.send_dict(packet)
            if verbose or packet["shot"]:
                print(f"[UDP -> {forwarder.host}:{forwarder.port}] {raw.decode('utf-8')}")

        try:
            async with BleakClient(
                device,
                disconnected_callback=on_disconnect,
            ) as client:
                print(f"[BLE] Connected to {device_name} ({device.address})")
                await client.start_notify(DATA_CHAR_UUID, on_notify)
                await disconnected.wait()
        except Exception as exc:
            print(f"[BLE] Connection error ({device_name}): {exc}", file=sys.stderr)
            await asyncio.sleep(retry_sec)


async def async_main(args: argparse.Namespace) -> None:
    names = [n.strip() for n in args.name.split(",") if n.strip()]
    if not names:
        raise ValueError("At least one BLE device name is required.")

    forwarder = UdpForwarder(args.host, args.udp_port)
    print(f"[UDP] Forwarding glove packets to {args.host}:{args.udp_port}")
    try:
        await asyncio.gather(
            *(run_device_loop(name, forwarder, args.verbose) for name in names)
        )
    finally:
        forwarder.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Bridge BLE notifications from XIAO nRF52840 Sense gloves to UDP JSON."
    )
    parser.add_argument(
        "--name",
        default="MocapGlove-R",
        help="BLE device name(s), comma-separated (default: MocapGlove-R)",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Destination UDP host (default: 127.0.0.1)",
    )
    parser.add_argument(
        "--udp-port",
        type=int,
        default=9001,
        help="Destination UDP port (default: 9001)",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Print every forwarded JSON packet (shot events always print)",
    )
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    try:
        asyncio.run(async_main(args))
    except KeyboardInterrupt:
        print("\n[EXIT] Stopped.")


if __name__ == "__main__":
    main()
