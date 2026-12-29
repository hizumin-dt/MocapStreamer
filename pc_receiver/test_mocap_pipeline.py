#!/usr/bin/env python3
"""
End-to-end automated tests verifying:
1. Exact JSON wire schema parity between iOS MotionPacket.swift and Python MocapReceiver
2. High-rate 60Hz UDP streaming, packet drop accounting, and out-of-order rejection
3. GameControlMapper deadzones, axes, and pinch/fist triggers
"""

import json
import socket
import time
import unittest

from game_input_example import GameControlMapper, apply_deadzone
from mocap_receiver import MocapReceiver, MotionFrame


def make_ios_packet(
    seq: int,
    yaw: float = 15.0,
    pitch: float = -6.5,
    roll: float = 2.0,
    hands: list[dict] | None = None,
) -> bytes:
    payload = {
        "v": 1,
        "seq": seq,
        "ts": round(time.time(), 4),
        "fps": 60.0,
        "face": {
            "detected": True,
            "yaw": yaw,
            "pitch": pitch,
            "roll": roll,
            "x": 0.512,
            "y": 0.421,
            "size": 0.285,
            "conf": 0.99,
        },
        "hands": hands
        if hands is not None
        else [
            {
                "side": "right",
                "x": 0.75,
                "y": 0.35,
                "wrist_x": 0.73,
                "wrist_y": 0.50,
                "size": 0.15,
                "pinch": 0.82,
                "openness": 0.20,
                "conf": 0.94,
            }
        ],
    }
    return json.dumps(payload, separators=(",", ":")).encode("utf-8")


class MocapPipelineTests(unittest.TestCase):
    def test_packet_schema_size_and_parsing(self) -> None:
        raw = make_ios_packet(seq=42)
        # Ensure single-datagram UDP packet size is well below standard 1472-byte Ethernet MTU
        self.assertLess(len(raw), 512)

        frame = MotionFrame.from_json_bytes(raw)
        self.assertEqual(frame.version, 1)
        self.assertEqual(frame.seq, 42)
        self.assertAlmostEqual(frame.camera_fps, 60.0)
        self.assertTrue(frame.face.detected)
        self.assertAlmostEqual(frame.face.yaw, 15.0)
        self.assertAlmostEqual(frame.face.pitch, -6.5)

        right = frame.hand("right")
        self.assertIsNotNone(right)
        assert right is not None
        self.assertAlmostEqual(right.x, 0.75)
        self.assertAlmostEqual(right.pinch, 0.82)
        self.assertAlmostEqual(right.openness, 0.20)
        self.assertIsNone(frame.hand("left"))

    def test_udp_streaming_drop_and_out_of_order(self) -> None:
        with MocapReceiver(host="127.0.0.1", port=0) as rx:
            port = rx.bound_port
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                # Send seq 1, 2, 5 (2 dropped), then stale seq 3 (ignored), then malformed
                sock.sendto(make_ios_packet(seq=1, yaw=5.0), ("127.0.0.1", port))
                sock.sendto(make_ios_packet(seq=2, yaw=10.0), ("127.0.0.1", port))
                sock.sendto(make_ios_packet(seq=5, yaw=20.0), ("127.0.0.1", port))
                sock.sendto(make_ios_packet(seq=3, yaw=-99.0), ("127.0.0.1", port))
                sock.sendto(b"{not-valid-json", ("127.0.0.1", port))

                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    st = rx.stats()
                    if st.packets_received >= 4 and st.malformed_packets >= 1:
                        break
                    time.sleep(0.01)

                latest = rx.latest()
                self.assertIsNotNone(latest)
                assert latest is not None
                self.assertEqual(latest.seq, 5)
                self.assertAlmostEqual(latest.face.yaw, 20.0)

                st = rx.stats()
                self.assertEqual(st.packets_received, 4)
                self.assertEqual(st.packets_dropped, 2)
                self.assertEqual(st.malformed_packets, 1)
            finally:
                sock.close()

    def test_60hz_burst_throughput(self) -> None:
        received_seqs: list[int] = []

        def on_frame(frame: MotionFrame) -> None:
            received_seqs.append(frame.seq)

        with MocapReceiver(host="127.0.0.1", port=0, on_frame=on_frame) as rx:
            port = rx.bound_port
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                for seq in range(1, 31):
                    sock.sendto(make_ios_packet(seq=seq, yaw=float(seq)), ("127.0.0.1", port))
                    time.sleep(1.0 / 120.0)

                deadline = time.monotonic() + 1.0
                while len(received_seqs) < 30 and time.monotonic() < deadline:
                    time.sleep(0.01)

                self.assertEqual(len(received_seqs), 30)
                self.assertEqual(rx.stats().packets_dropped, 0)
            finally:
                sock.close()

    def test_drain_latest_delivers_newest_frame(self) -> None:
        with MocapReceiver(host="127.0.0.1", port=0, drain_latest=True) as rx:
            port = rx.bound_port
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                for seq in range(1, 21):
                    sock.sendto(make_ios_packet(seq=seq, yaw=float(seq)), ("127.0.0.1", port))

                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    latest = rx.latest()
                    if latest is not None and latest.seq == 20:
                        break
                    time.sleep(0.01)

                latest = rx.latest()
                self.assertIsNotNone(latest)
                assert latest is not None
                self.assertEqual(latest.seq, 20)
                self.assertAlmostEqual(latest.face.yaw, 20.0)
                self.assertEqual(rx.stats().packets_received, 20)
            finally:
                sock.close()

    def test_game_control_mapper(self) -> None:
        self.assertEqual(apply_deadzone(0.05, deadzone=0.1), 0.0)
        self.assertAlmostEqual(apply_deadzone(1.0, deadzone=0.1), 1.0)
        self.assertAlmostEqual(apply_deadzone(-1.0, deadzone=0.1), -1.0)

        frame = MotionFrame.from_json_bytes(make_ios_packet(seq=10, yaw=30.0, pitch=-22.0, roll=0.0))
        mapper = GameControlMapper()
        ctrl = mapper.map_frame(frame)

        self.assertAlmostEqual(ctrl.look_x, 1.0)
        self.assertAlmostEqual(ctrl.look_y, -1.0)
        self.assertEqual(ctrl.lean, 0.0)
        self.assertTrue(ctrl.hand_active)
        self.assertGreater(ctrl.aim_x, 0.4)
        self.assertGreater(ctrl.aim_y, 0.2)
        self.assertTrue(ctrl.pinch_right)
        self.assertTrue(ctrl.fist_right)
        self.assertFalse(ctrl.pinch_left)


if __name__ == "__main__":
    unittest.main(verbosity=2)
