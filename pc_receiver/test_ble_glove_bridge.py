#!/usr/bin/env python3
"""Unit tests for ble_glove_bridge.py (no BLE hardware or bleak required)."""

from __future__ import annotations

import json
import socket
import struct
import unittest

from ble_glove_bridge import (
    FLAG_IMU_OK,
    FLAG_SHOT,
    PACKET_IMU_SIZE,
    PACKET_IMU_STRUCT,
    PACKET_SIZE,
    PACKET_STRUCT,
    UdpForwarder,
    decode_ble_packet,
)


class TestBleGloveBridge(unittest.TestCase):
    def test_packet_sizes(self) -> None:
        self.assertEqual(PACKET_SIZE, 15)
        self.assertEqual(PACKET_IMU_SIZE, 27)

    def test_decode_legacy_15byte_right_hand(self) -> None:
        raw = PACKET_STRUCT.pack(0, 42, 0, 742, 120, 50, 1000, FLAG_SHOT, 220)
        pkt = decode_ble_packet(raw)
        self.assertEqual(pkt["side"], "right")
        self.assertEqual(pkt["seq"], 42)
        self.assertEqual(
            pkt["fingers"],
            {
                "thumb": 0.0,
                "index": 0.742,
                "middle": 0.12,
                "ring": 0.05,
                "pinky": 1.0,
            },
        )
        self.assertFalse(pkt["imu"]["ok"])
        self.assertEqual(pkt["imu"]["accel_mag"], 0.0)
        self.assertTrue(pkt["shot"])
        self.assertEqual(pkt["motor"], 220)

    def test_decode_27byte_imu_packet(self) -> None:
        raw = PACKET_IMU_STRUCT.pack(
            1,
            99,
            100,
            850,
            200,
            300,
            400,
            FLAG_SHOT | FLAG_IMU_OK,
            -180,
            0,
            1000,
            0,
            300,   # 30.0 deg/s
            -400,  # -40.0 deg/s
            0,
        )
        pkt = decode_ble_packet(raw)
        self.assertEqual(pkt["side"], "left")
        self.assertEqual(pkt["seq"], 99)
        self.assertTrue(pkt["shot"])
        self.assertEqual(pkt["motor"], -180)
        self.assertTrue(pkt["imu"]["ok"])
        self.assertEqual(pkt["imu"]["ax"], 0.0)
        self.assertEqual(pkt["imu"]["ay"], 1.0)
        self.assertEqual(pkt["imu"]["az"], 0.0)
        self.assertEqual(pkt["imu"]["accel_mag"], 1.0)
        self.assertEqual(pkt["imu"]["gx"], 30.0)
        self.assertEqual(pkt["imu"]["gy"], -40.0)
        self.assertEqual(pkt["imu"]["gz"], 0.0)
        self.assertEqual(pkt["imu"]["gyro_mag"], 50.0)

    def test_decode_left_hand_negative_motor_and_clamping(self) -> None:
        raw = PACKET_STRUCT.pack(1, 255, 1200, 500, 250, 0, 999, 0, -200)
        pkt = decode_ble_packet(raw)
        self.assertEqual(pkt["side"], "left")
        self.assertEqual(pkt["seq"], 255)
        self.assertEqual(pkt["fingers"]["thumb"], 1.0)
        self.assertEqual(pkt["fingers"]["pinky"], 0.999)
        self.assertFalse(pkt["shot"])
        self.assertEqual(pkt["motor"], -200)

    def test_decode_invalid_length_raises(self) -> None:
        with self.assertRaises(ValueError):
            decode_ble_packet(b"\x00" * 10)

    def test_udp_forwarder_roundtrip(self) -> None:
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0))
        rx.settimeout(1.0)
        port = rx.getsockname()[1]

        fwd = UdpForwarder("127.0.0.1", port)
        try:
            ble_raw = struct.pack(
                "<BB5HBh6h",
                0,
                7,
                100,
                800,
                200,
                300,
                400,
                FLAG_SHOT | FLAG_IMU_OK,
                220,
                500,
                0,
                866,
                100,
                -200,
                300,
            )
            decoded = decode_ble_packet(ble_raw)
            fwd.send_dict(decoded)

            data, _addr = rx.recvfrom(4096)
            received = json.loads(data.decode("utf-8"))
            self.assertEqual(received, decoded)
        finally:
            fwd.close()
            rx.close()


if __name__ == "__main__":
    unittest.main()
