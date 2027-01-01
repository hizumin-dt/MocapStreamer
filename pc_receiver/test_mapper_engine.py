#!/usr/bin/env python3
"""
Unit & end-to-end HTTP/UDP integration tests for mapper_engine.py and mapper_app.py.
"""

from __future__ import annotations

import json
import socket
import tempfile
import threading
import time
import unittest
import urllib.request
from pathlib import Path

from mapper_app import DEFAULT_PROFILES_DIR, MapperRuntime, create_server
from mapper_engine import (
    ALL_OUTPUT_NAMES,
    ActionRule,
    AxisRule,
    Condition,
    DryRunInputBackend,
    GloveFrame,
    MapperProfile,
    UnifiedMapperEngine,
    WindowsSendInputBackend,
    build_snapshot,
    create_native_input_backend,
)
from mocap_receiver import FaceData, HandData, MotionFrame


def _make_motion_frame(
    yaw: float = 0.0,
    pitch: float = 0.0,
    led_x: float = 0.5,
    led_y: float = 0.5,
    led_present: bool = True,
) -> MotionFrame:
    hands = (
        (
            HandData(
                side="led_green",
                x=led_x,
                y=led_y,
                wrist_x=led_x,
                wrist_y=led_y,
                size=0.1,
                pinch=0.0,
                openness=0.5,
                conf=0.95,
            ),
        )
        if led_present
        else ()
    )
    return MotionFrame(
        version=1,
        seq=1,
        ts=1.0,
        camera_fps=60.0,
        face=FaceData(detected=True, yaw=yaw, pitch=pitch, roll=0.0, x=0.5, y=0.5, size=0.3, conf=0.98),
        hands=hands,
        received_at=time.monotonic(),
    )


def _make_glove(
    side: str = "right",
    thumb: float = 0.0,
    index: float = 0.0,
    middle: float = 0.0,
    ring: float = 0.0,
    pinky: float = 0.0,
    ax: float = 0.0,
    ay: float = 0.0,
    az: float = 1.0,
    gx: float = 0.0,
    gy: float = 0.0,
    gz: float = 0.0,
    shot: bool = False,
) -> GloveFrame:
    return GloveFrame.from_dict(
        {
            "side": side,
            "seq": 10,
            "fingers": {
                "thumb": thumb,
                "index": index,
                "middle": middle,
                "ring": ring,
                "pinky": pinky,
            },
            "imu": {"ok": True, "ax": ax, "ay": ay, "az": az, "gx": gx, "gy": gy, "gz": gz},
            "shot": shot,
            "motor": 220 if shot else 0,
        }
    )


class TestMapperEngine(unittest.TestCase):
    def test_multi_source_and_combo_with_hysteresis(self) -> None:
        profile = MapperProfile(
            name="Combo Test",
            action_rules=(
                ActionRule(
                    id="super_fire",
                    name="LED up + Right index + Face right -> mouse_left + shift",
                    conditions=(
                        Condition("led.y", "<=", 0.30, hysteresis=0.05),
                        Condition("glove.right.index", ">=", 0.70, hysteresis=0.15),
                        Condition("face.yaw", ">=", 15.0, hysteresis=3.0),
                    ),
                    outputs=("mouse_left", "shift"),
                    mode="hold",
                ),
            ),
        )
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend)

        # Missing glove -> must NOT fire
        snap_missing = build_snapshot(motion_frame=_make_motion_frame(yaw=20.0, led_y=0.2))
        res = engine.update(snap_missing, now=1.0)
        self.assertEqual(res["pressed"], [])

        # All 3 conditions satisfied -> fires both mouse_left and shift
        snap_hit = build_snapshot(
            motion_frame=_make_motion_frame(yaw=20.0, led_y=0.2),
            glove_right=_make_glove(index=0.8),
        )
        res = engine.update(snap_hit, now=1.02)
        self.assertEqual(res["pressed"], ["mouse_left", "shift"])

        # Inside hysteresis band (index=0.60 >= 0.70 - 0.15) -> stays held
        snap_hyst = build_snapshot(
            motion_frame=_make_motion_frame(yaw=13.0, led_y=0.33),
            glove_right=_make_glove(index=0.60),
        )
        res = engine.update(snap_hyst, now=1.04)
        self.assertEqual(res["pressed"], ["mouse_left", "shift"])

        # Below hysteresis band -> releases
        snap_off = build_snapshot(
            motion_frame=_make_motion_frame(yaw=13.0, led_y=0.33),
            glove_right=_make_glove(index=0.40),
        )
        res = engine.update(snap_off, now=1.06)
        self.assertEqual(res["pressed"], [])

    def test_imu_accel_tap_and_wheel_output(self) -> None:
        profile = MapperProfile(
            name="IMU Tap",
            action_rules=(
                ActionRule(
                    id="shake_reload",
                    name="Shake -> R",
                    conditions=(Condition("glove.right.accel_mag", ">=", 2.0, hysteresis=0.3),),
                    outputs=("r",),
                    mode="tap",
                    tap_ms=80,
                    cooldown_ms=300,
                ),
                ActionRule(
                    id="left_twist_wheel",
                    name="Left gyro Z -> wheel_up",
                    conditions=(Condition("glove.left.gz", ">=", 100.0, hysteresis=20.0),),
                    outputs=("wheel_up",),
                    mode="tap",
                    tap_ms=50,
                    cooldown_ms=100,
                ),
            ),
        )
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend)

        snap_shake = build_snapshot(
            glove_right=_make_glove(ax=2.5, ay=0.0, az=0.0),
            glove_left=_make_glove(side="left", gz=140.0),
        )
        res = engine.update(snap_shake, now=10.0)
        self.assertIn("r", res["pressed"])
        self.assertEqual(backend.wheel_total, 1)

        # After tap_ms expires, 'r' releases even if still shaking
        res2 = engine.update(snap_shake, now=10.10)
        self.assertEqual(res2["pressed"], [])

    def test_axis_mouse_movement_gating_and_accumulator(self) -> None:
        profile = MapperProfile(
            name="Axis Test",
            axis_rules=(
                AxisRule(
                    id="gyro_aim_x",
                    name="Gyro Z -> Mouse X",
                    channel="glove.right.gz",
                    target="mouse_x",
                    center=0.0,
                    deadzone=10.0,
                    sensitivity=2.0,
                    curve=1.0,
                    max_speed=1000.0,
                    invert=False,
                    conditions=(Condition("glove.right.thumb", ">=", 0.6, hysteresis=0.1),),
                ),
            ),
        )
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend)

        # Gate closed (thumb=0.0) -> no mouse movement
        snap_gated = build_snapshot(glove_right=_make_glove(thumb=0.0, gz=110.0))
        res0 = engine.update(snap_gated, now=1.0)
        self.assertEqual(res0["dx"], 0)

        # Gate open (thumb=0.8), gz=110 -> effective=100 -> speed=200 px/s
        snap_move = build_snapshot(glove_right=_make_glove(thumb=0.8, gz=110.0))
        res1 = engine.update(snap_move, now=1.05)  # dt=0.05s -> 10 px
        self.assertEqual(res1["dx"], 10)
        self.assertEqual(backend.mouse_dx_total, 10)

    def test_sample_profile_loads_cleanly(self) -> None:
        sample = DEFAULT_PROFILES_DIR / "game" / "fps_face_ads_gyro.json"
        self.assertTrue(sample.exists())
        profile = MapperProfile.from_json_file(sample)
        self.assertGreaterEqual(len(profile.action_rules), 1)
        self.assertGreaterEqual(len(profile.axis_rules), 1)

    def test_face_aim_plus_ads_gyro_profile(self) -> None:
        sample = DEFAULT_PROFILES_DIR / "game" / "fps_face_ads_gyro.json"
        self.assertTrue(sample.exists())
        profile = MapperProfile.from_json_file(sample)
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend)

        # Without ADS (thumb=0.0): face moves mouse_x, right-hand gyro stays gated off
        snap_hip = build_snapshot(
            motion_frame=_make_motion_frame(yaw=14.0, pitch=0.0),
            glove_right=_make_glove(thumb=0.0, gz=-50.0, gy=40.0),
        )
        res_hip = engine.update(snap_hip, now=1.0)
        self.assertIn("aim_face_yaw", res_hip["active_axes"])
        self.assertNotIn("ads_gyro_x", res_hip["active_axes"])
        self.assertNotIn("ads_gyro_y", res_hip["active_axes"])
        self.assertNotIn("mouse_right", res_hip["pressed"])
        self.assertGreater(res_hip["dx"], 0)

        # With ADS (thumb=0.85): mouse_right held + gyro fine aim activates alongside face aim
        snap_ads = build_snapshot(
            motion_frame=_make_motion_frame(yaw=14.0, pitch=0.0),
            glove_right=_make_glove(thumb=0.85, gz=-50.0, gy=40.0),
        )
        res_ads = engine.update(snap_ads, now=1.05)
        self.assertIn("mouse_right", res_ads["pressed"])
        self.assertIn("aim_face_yaw", res_ads["active_axes"])
        self.assertIn("ads_gyro_x", res_ads["active_axes"])
        self.assertIn("ads_gyro_y", res_ads["active_axes"])
        self.assertGreater(res_ads["dx"], 0)
        self.assertGreater(res_ads["dy"], 0)

    def test_dual_led_distance_proximity_and_single_hand_safety(self) -> None:
        profile = MapperProfile(
            name="Dual LED Test",
            action_rules=(
                ActionRule(
                    id="hands_close",
                    name="両手LEDが近い -> e",
                    conditions=(
                        Condition("led.distance", "<=", 0.20, hysteresis=0.05),
                    ),
                    outputs=("e",),
                    mode="hold",
                ),
            ),
        )
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend)

        # Single LED only -> led.distance unavailable -> must NOT fire
        single = _make_motion_frame(led_x=0.5, led_y=0.5, led_present=True)
        snap_single = build_snapshot(motion_frame=single)
        self.assertEqual(snap_single.values["led.both_present"], 0.0)
        self.assertFalse(snap_single.is_channel_available("led.distance"))
        self.assertEqual(engine.update(snap_single, now=1.0)["pressed"], [])

        # Two LEDs far apart (distance = 0.6) -> must NOT fire
        far_frame = MotionFrame(
            version=1,
            seq=2,
            ts=2.0,
            camera_fps=60.0,
            face=FaceData(),
            hands=(
                HandData("led_left", 0.2, 0.5, 0.2, 0.5, 0.1, 0.0, 0.0, 0.9),
                HandData("led_right", 0.8, 0.5, 0.8, 0.5, 0.1, 0.0, 0.0, 0.9),
            ),
            received_at=time.monotonic(),
        )
        snap_far = build_snapshot(motion_frame=far_frame)
        self.assertAlmostEqual(snap_far.values["led.distance"], 0.6, places=3)
        self.assertEqual(engine.update(snap_far, now=1.02)["pressed"], [])

        # Two LEDs close together (distance = 0.10 <= 0.20) -> fires 'e'
        close_frame = MotionFrame(
            version=1,
            seq=3,
            ts=3.0,
            camera_fps=60.0,
            face=FaceData(),
            hands=(
                HandData("led_left", 0.46, 0.50, 0.46, 0.50, 0.1, 0.0, 0.0, 0.9),
                HandData("led_right", 0.54, 0.56, 0.54, 0.56, 0.1, 0.0, 0.0, 0.9),
            ),
            received_at=time.monotonic(),
        )
        snap_close = build_snapshot(motion_frame=close_frame)
        self.assertAlmostEqual(snap_close.values["led.distance"], 0.1, places=3)
        self.assertEqual(engine.update(snap_close, now=1.04)["pressed"], ["e"])

    def test_dual_led_vertical_alignment_dx_dy_and_single_hand_safety(self) -> None:
        profile = MapperProfile(
            name="Vertical LED Test",
            action_rules=(
                ActionRule(
                    id="x_aligned_any",
                    name="LED X一致 -> v",
                    conditions=(Condition("led.dx", "<=", 0.08, hysteresis=0.03),),
                    outputs=("v",),
                    mode="hold",
                ),
                ActionRule(
                    id="vertical_stacked",
                    name="LED 上下並び (X一致 & Y離れ) -> q",
                    conditions=(
                        Condition("led.dx", "<=", 0.08, hysteresis=0.03),
                        Condition("led.dy", ">=", 0.15, hysteresis=0.03),
                    ),
                    outputs=("q",),
                    mode="hold",
                ),
            ),
        )
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend)

        # Single LED only -> led.dx / led.dy unavailable -> must NOT fire
        snap_single = build_snapshot(motion_frame=_make_motion_frame(led_x=0.5, led_y=0.5, led_present=True))
        self.assertFalse(snap_single.is_channel_available("led.dx"))
        self.assertFalse(snap_single.is_channel_available("led.dy"))
        self.assertEqual(engine.update(snap_single, now=1.0)["pressed"], [])

        # Horizontally aligned (dx=0.50, dy=0.00) -> neither fires
        horiz_frame = MotionFrame(
            version=1,
            seq=2,
            ts=2.0,
            camera_fps=60.0,
            face=FaceData(),
            hands=(
                HandData("led_left", 0.25, 0.50, 0.25, 0.50, 0.1, 0.0, 0.0, 0.9),
                HandData("led_right", 0.75, 0.50, 0.75, 0.50, 0.1, 0.0, 0.0, 0.9),
            ),
            received_at=time.monotonic(),
        )
        snap_horiz = build_snapshot(motion_frame=horiz_frame)
        self.assertAlmostEqual(snap_horiz.values["led.dx"], 0.5, places=3)
        self.assertAlmostEqual(snap_horiz.values["led.dy"], 0.0, places=3)
        self.assertEqual(engine.update(snap_horiz, now=1.02)["pressed"], [])

        # Touching together (dx=0.01, dy=0.02) -> only x_aligned_any fires, not vertical_stacked
        touch_frame = MotionFrame(
            version=1,
            seq=3,
            ts=3.0,
            camera_fps=60.0,
            face=FaceData(),
            hands=(
                HandData("led_left", 0.50, 0.50, 0.50, 0.50, 0.1, 0.0, 0.0, 0.9),
                HandData("led_right", 0.51, 0.52, 0.51, 0.52, 0.1, 0.0, 0.0, 0.9),
            ),
            received_at=time.monotonic(),
        )
        snap_touch = build_snapshot(motion_frame=touch_frame)
        self.assertEqual(engine.update(snap_touch, now=1.04)["pressed"], ["v"])

        # Vertically stacked (dx=0.02, dy=0.40) -> both 'q' and 'v' fire
        vert_frame = MotionFrame(
            version=1,
            seq=4,
            ts=4.0,
            camera_fps=60.0,
            face=FaceData(),
            hands=(
                HandData("led_left", 0.50, 0.25, 0.50, 0.25, 0.1, 0.0, 0.0, 0.9),
                HandData("led_right", 0.52, 0.65, 0.52, 0.65, 0.1, 0.0, 0.0, 0.9),
            ),
            received_at=time.monotonic(),
        )
        snap_vert = build_snapshot(motion_frame=vert_frame)
        self.assertAlmostEqual(snap_vert.values["led.dx"], 0.02, places=3)
        self.assertAlmostEqual(snap_vert.values["led.dy"], 0.40, places=3)
        self.assertEqual(engine.update(snap_vert, now=1.06)["pressed"], ["q", "v"])

        # Overrides recompute led.dx / led.dy from led.left.* and led.right.*
        snap_ov = build_snapshot(
            overrides={"led.left.x": 0.48, "led.right.x": 0.51, "led.left.y": 0.20, "led.right.y": 0.70}
        )
        self.assertTrue(snap_ov.is_channel_available("led.dx"))
        self.assertAlmostEqual(snap_ov.values["led.dx"], 0.03, places=3)
        self.assertAlmostEqual(snap_ov.values["led.dy"], 0.50, places=3)

        # Direct override of led.dx marks dual LED available
        snap_ov_direct = build_snapshot(overrides={"led.dx": 0.04})
        self.assertTrue(snap_ov_direct.is_channel_available("led.dx"))
        self.assertAlmostEqual(snap_ov_direct.values["led.dx"], 0.04, places=3)

    def test_batched_backend_flush_once_per_tick(self) -> None:
        class SpyBatchedBackend(DryRunInputBackend):
            def __init__(self) -> None:
                super().__init__()
                self.begin_calls = 0
                self.flush_calls = 0

            def begin_batch(self) -> None:
                self.begin_calls += 1

            def flush(self) -> None:
                self.flush_calls += 1

        profile = MapperProfile(
            name="Batch Test",
            action_rules=(
                ActionRule(
                    id="multi_out",
                    name="Multi key",
                    conditions=(Condition("glove.right.index", ">=", 0.7),),
                    outputs=("w", "shift", "mouse_left"),
                    mode="hold",
                ),
            ),
            axis_rules=(
                AxisRule(
                    id="yaw_x",
                    name="Yaw",
                    channel="face.yaw",
                    target="mouse_x",
                    deadzone=2.0,
                    sensitivity=20.0,
                    curve=1.0,
                ),
            ),
        )
        backend = SpyBatchedBackend()
        engine = UnifiedMapperEngine(profile, backend)
        snap = build_snapshot(
            motion_frame=_make_motion_frame(yaw=12.0),
            glove_right=_make_glove(index=0.9),
        )
        engine.update(snap, now=1.0)
        self.assertEqual(backend.begin_calls, 1)
        self.assertEqual(backend.flush_calls, 1)
        self.assertEqual(backend.pressed, {"w", "shift", "mouse_left"})
        self.assertGreater(backend.mouse_dx_total, 0)

    def test_windows_sendinput_backend_key_map_and_batching(self) -> None:
        dispatched_batches: list[list[dict]] = []
        win = WindowsSendInputBackend(send_input_fn=lambda batch: dispatched_batches.append(batch))

        # Every catalog output name must be supported cleanly
        for code in ALL_OUTPUT_NAMES:
            win.press(code)
            win.release(code)
        self.assertEqual(win.pressed, set())
        self.assertGreater(len(dispatched_batches), 0)

        # Batching groups keys, mouse move, and wheel into one SendInput dispatch
        dispatched_batches.clear()
        win.begin_batch()
        win.press("w")
        win.press("mouse_left")
        win.move_mouse(12, -5)
        win.scroll_wheel(2)
        self.assertEqual(dispatched_batches, [])
        win.flush()
        self.assertEqual(len(dispatched_batches), 1)
        batch = dispatched_batches[0]
        self.assertEqual(len(batch), 4)
        self.assertEqual(batch[0]["kind"], "kbd")
        self.assertEqual(batch[0]["vk"], ord("W"))
        self.assertEqual(batch[0]["scan"], 0x11)
        self.assertTrue(batch[0]["flags"] & WindowsSendInputBackend.KEYEVENTF_SCANCODE)
        self.assertEqual(batch[1]["flags"], WindowsSendInputBackend.MOUSEEVENTF_LEFTDOWN)
        self.assertEqual(batch[2]["dx"], 12)
        self.assertEqual(batch[2]["dy"], -5)
        self.assertEqual(batch[3]["data"], 2 * WindowsSendInputBackend.WHEEL_DELTA)

        # release_all emits all releases in a single batch
        dispatched_batches.clear()
        win.release_all()
        self.assertEqual(len(dispatched_batches), 1)
        self.assertEqual(len(dispatched_batches[0]), 2)
        self.assertEqual(win.pressed, set())

        # OS factory rejects win32 ctypes init cleanly on non-Windows hosts
        with self.assertRaises(RuntimeError):
            create_native_input_backend(platform="win32")

    def test_haptic_single_and_continuous_repeat(self) -> None:
        haptic_log: list[tuple[str, str]] = []
        profile = MapperProfile(
            name="Haptic Test",
            action_rules=(
                ActionRule(
                    id="semi_shot",
                    name="Single pulse",
                    conditions=(Condition("glove.left.index", ">=", 0.7),),
                    outputs=("q",),
                    mode="hold",
                    haptic="left",
                    haptic_repeat_ms=0,
                ),
                ActionRule(
                    id="auto_shot",
                    name="Continuous recoil",
                    conditions=(Condition("glove.right.index", ">=", 0.7),),
                    outputs=("mouse_left",),
                    mode="hold",
                    haptic="right",
                    haptic_repeat_ms=150,
                ),
            ),
        )
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend, on_haptic=lambda rid, tgt: haptic_log.append((rid, tgt)))

        snap_hold = build_snapshot(
            glove_right=_make_glove(side="right", index=0.9),
            glove_left=_make_glove(side="left", index=0.9),
        )
        engine.update(snap_hold, now=1.00)
        self.assertEqual(haptic_log, [("semi_shot", "left"), ("auto_shot", "right")])

        # 80ms later: neither repeats
        engine.update(snap_hold, now=1.08)
        self.assertEqual(len(haptic_log), 2)

        # 160ms later: only auto_shot repeats (semi_shot stays single-pulse)
        engine.update(snap_hold, now=1.16)
        self.assertEqual(haptic_log, [("semi_shot", "left"), ("auto_shot", "right"), ("auto_shot", "right")])

        # Release: no more pulses
        snap_off = build_snapshot(
            glove_right=_make_glove(side="right", index=0.0),
            glove_left=_make_glove(side="left", index=0.0),
        )
        engine.update(snap_off, now=1.50)
        self.assertEqual(len(haptic_log), 3)

    def test_axis_smoothing_ramps_smoothly_and_stops_cleanly(self) -> None:
        profile = MapperProfile(
            name="Smoothing Test",
            axis_rules=(
                AxisRule(
                    id="smooth_yaw",
                    name="Smooth Yaw",
                    channel="face.yaw",
                    target="mouse_x",
                    center=0.0,
                    deadzone=0.0,
                    sensitivity=100.0,
                    curve=1.0,
                    max_speed=1000.0,
                    smoothing=0.6,
                ),
            ),
        )
        backend = DryRunInputBackend()
        engine = UnifiedMapperEngine(profile, backend)

        snap_move = build_snapshot(motion_frame=_make_motion_frame(yaw=10.0))
        # First tick ramps up smoothly (less than unsmoothed 1000 * 0.0167 = 16 px)
        r1 = engine.update(snap_move, now=1.0)
        r2 = engine.update(snap_move, now=1.0 + 1.0 / 60.0)
        self.assertGreater(r1["dx"], 0)
        self.assertGreater(r2["dx"], r1["dx"])
        self.assertLess(r1["dx"], 16)

        # Returning to zero decays smoothly to 0 with no permanent drift
        snap_zero = build_snapshot(motion_frame=_make_motion_frame(yaw=0.0))
        t = 1.0 + 2.0 / 60.0
        last_dx = 1
        for _ in range(40):
            last_dx = engine.update(snap_zero, now=t)["dx"]
            t += 1.0 / 60.0
        self.assertEqual(last_dx, 0)
        self.assertEqual(engine._axis_smoothed["smooth_yaw"], 0.0)

    def test_axis_relative_one_to_one_and_hybrid_modes(self) -> None:
        # 1. Relative (1:1 delta) mode: first frame seeds with zero jump, holding still outputs 0
        rel_profile = MapperProfile(
            name="Relative Test",
            axis_rules=(
                AxisRule(
                    id="rel_yaw",
                    name="1:1 Yaw",
                    channel="face.yaw",
                    target="mouse_x",
                    sensitivity=5.0,
                    axis_mode="relative",
                ),
            ),
        )
        rel_engine = UnifiedMapperEngine(rel_profile, DryRunInputBackend())
        self.assertEqual(rel_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=10.0)), now=1.0)["dx"], 0)
        # Move +4 deg -> exactly +20 px
        self.assertEqual(rel_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=14.0)), now=1.02)["dx"], 20)
        # Stop at 14 deg -> exactly 0 px
        self.assertEqual(rel_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=14.0)), now=1.04)["dx"], 0)
        # Return -4 deg -> exactly -20 px
        self.assertEqual(rel_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=10.0)), now=1.06)["dx"], -20)

        # 2. Hybrid mode: inside edge_zone=20 acts 1:1; beyond edge_zone=20 keeps turning continuously
        hyb_profile = MapperProfile(
            name="Hybrid Test",
            axis_rules=(
                AxisRule(
                    id="hyb_yaw",
                    name="Hybrid Yaw",
                    channel="face.yaw",
                    target="mouse_x",
                    center=0.0,
                    sensitivity=10.0,
                    curve=1.0,
                    max_speed=1000.0,
                    axis_mode="hybrid",
                    edge_zone=20.0,
                ),
            ),
        )
        hyb_engine = UnifiedMapperEngine(hyb_profile, DryRunInputBackend())
        self.assertEqual(hyb_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=0.0)), now=2.0)["dx"], 0)
        # Inside center (yaw=5) -> 1:1 (+50 px), then holding still stops (0 px)
        self.assertEqual(hyb_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=5.0)), now=2.02)["dx"], 50)
        self.assertEqual(hyb_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=5.0)), now=2.04)["dx"], 0)
        # Beyond edge_zone (yaw=30, effective=10, speed=100 px/s) -> keeps rotating while held still
        self.assertGreater(hyb_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=30.0)), now=2.09)["dx"], 0)
        self.assertGreater(hyb_engine.update(build_snapshot(motion_frame=_make_motion_frame(yaw=30.0)), now=2.14)["dx"], 0)

    def test_axis_fast_motion_damper_suppresses_spikes(self) -> None:
        # 1. Relative mode with smoothing suppresses a single-frame spike and stays within max_speed
        rel_unsmoothed = UnifiedMapperEngine(
            MapperProfile(
                name="Unsmoothed Rel",
                axis_rules=(
                    AxisRule(
                        id="rel_raw",
                        name="Raw",
                        channel="face.yaw",
                        target="mouse_x",
                        sensitivity=25.0,
                        max_speed=900.0,
                        axis_mode="relative",
                        smoothing=0.0,
                    ),
                ),
            ),
            DryRunInputBackend(),
        )
        rel_damped = UnifiedMapperEngine(
            MapperProfile(
                name="Damped Rel",
                axis_rules=(
                    AxisRule(
                        id="rel_damp",
                        name="Damped",
                        channel="face.yaw",
                        target="mouse_x",
                        sensitivity=25.0,
                        max_speed=900.0,
                        axis_mode="relative",
                        smoothing=0.55,
                    ),
                ),
            ),
            DryRunInputBackend(),
        )
        dt = 1.0 / 60.0
        # Seed both engines at yaw=0
        rel_unsmoothed.update(build_snapshot(motion_frame=_make_motion_frame(yaw=0.0)), now=1.0)
        rel_damped.update(build_snapshot(motion_frame=_make_motion_frame(yaw=0.0)), now=1.0)

        # Fast ramp with alternating +/-4 deg wobble spikes
        yaws = [5.0, 14.0, 11.0, 22.0, 18.0, 30.0, 25.0, 35.0]
        raw_jumps: list[int] = []
        damped_jumps: list[int] = []
        t = 1.0 + dt
        prev_raw = 0
        prev_damp = 0
        for y in yaws:
            dx_raw = rel_unsmoothed.update(build_snapshot(motion_frame=_make_motion_frame(yaw=y)), now=t)["dx"]
            dx_damp = rel_damped.update(build_snapshot(motion_frame=_make_motion_frame(yaw=y)), now=t)["dx"]
            raw_jumps.append(abs(dx_raw - prev_raw))
            damped_jumps.append(abs(dx_damp - prev_damp))
            prev_raw = dx_raw
            prev_damp = dx_damp
            t += dt

        self.assertLess(max(damped_jumps), max(raw_jumps))
        self.assertLessEqual(abs(rel_damped._axis_smoothed["rel_damp"]), 900.0)

        # 2. Rate mode with smoothing dampens sudden back-and-forth spikes while tracking direction
        rate_unsmoothed = UnifiedMapperEngine(
            MapperProfile(
                name="Unsmoothed Rate",
                axis_rules=(
                    AxisRule(
                        id="rate_raw",
                        name="Raw Rate",
                        channel="face.yaw",
                        target="mouse_x",
                        sensitivity=40.0,
                        curve=1.0,
                        max_speed=1000.0,
                        axis_mode="rate",
                        smoothing=0.0,
                    ),
                ),
            ),
            DryRunInputBackend(),
        )
        rate_damped = UnifiedMapperEngine(
            MapperProfile(
                name="Damped Rate",
                axis_rules=(
                    AxisRule(
                        id="rate_damp",
                        name="Damped Rate",
                        channel="face.yaw",
                        target="mouse_x",
                        sensitivity=40.0,
                        curve=1.0,
                        max_speed=1000.0,
                        axis_mode="rate",
                        smoothing=0.55,
                    ),
                ),
            ),
            DryRunInputBackend(),
        )
        rate_unsmoothed.update(build_snapshot(motion_frame=_make_motion_frame(yaw=10.0)), now=2.0)
        rate_damped.update(build_snapshot(motion_frame=_make_motion_frame(yaw=10.0)), now=2.0)
        r_raw_spike = rate_unsmoothed.update(build_snapshot(motion_frame=_make_motion_frame(yaw=35.0)), now=2.0 + dt)["dx"]
        r_damp_spike = rate_damped.update(build_snapshot(motion_frame=_make_motion_frame(yaw=35.0)), now=2.0 + dt)["dx"]
        self.assertGreater(r_damp_spike, 0)
        self.assertLess(r_damp_spike, r_raw_spike)


class TestMapperAppIntegration(unittest.TestCase):
    def _http_json(self, base_url: str, path: str, method: str = "GET", body: dict | None = None) -> dict:
        data = None if body is None else json.dumps(body).encode("utf-8")
        req = urllib.request.Request(
            f"{base_url}{path}",
            data=data,
            method=method,
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(req, timeout=2.0) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def test_http_api_udp_fusion_and_profile_save(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runtime = MapperRuntime(
                iphone_port=0,
                glove_port=0,
                profiles_dir=Path(tmp),
                output_mode="dry-run",
                enable_ble=False,
            )
            runtime.start()
            iphone_port = runtime._iphone_rx._sock.getsockname()[1]  # type: ignore[union-attr]
            glove_port = runtime._glove_rx._sock.getsockname()[1]    # type: ignore[union-attr]

            server = create_server(runtime, "127.0.0.1", 0)
            web_port = server.server_address[1]
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            base_url = f"http://127.0.0.1:{web_port}"

            tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                # 1. Verify HTML page renders
                with urllib.request.urlopen(f"{base_url}/", timeout=2.0) as resp:
                    html = resp.read().decode("utf-8")
                    self.assertIn("MocapStreamer Mapper", html)
                    self.assertIn("btn-quit", html)

                # 2. Save a custom user profile via API
                custom_profile = {
                    "name": "マイFPS設定",
                    "action_rules": [
                        {
                            "id": "custom_shoot",
                            "name": "人差し指 + 顔右 -> mouse_left",
                            "enabled": True,
                            "conditions": [
                                {"channel": "glove.right.index", "op": ">=", "value": 0.7, "hysteresis": 0.1},
                                {"channel": "face.yaw", "op": ">=", "value": 10.0, "hysteresis": 2.0},
                            ],
                            "outputs": ["mouse_left"],
                            "mode": "hold",
                        }
                    ],
                    "axis_rules": [],
                }
                saved = self._http_json(
                    base_url,
                    "/api/profiles/save",
                    method="POST",
                    body={"profile_id": "my_fps", "profile": custom_profile},
                )
                self.assertEqual(saved["saved"]["profile_id"], "my_fps")
                self.assertTrue((Path(tmp) / "game" / "my_fps.json").exists())

                # 3. Send real UDP packets to both iPhone and Glove ports
                iphone_pkt = json.dumps(
                    {
                        "v": 1,
                        "seq": 1,
                        "ts": 1.0,
                        "fps": 60.0,
                        "face": {"detected": True, "yaw": 22.0, "pitch": 0.0, "roll": 0.0, "x": 0.5, "y": 0.5, "size": 0.3, "conf": 0.99},
                        "hands": [{"side": "led_green", "x": 0.65, "y": 0.4, "wrist_x": 0.65, "wrist_y": 0.4, "size": 0.1, "pinch": 0.0, "openness": 0.5, "conf": 0.9}],
                    }
                ).encode("utf-8")
                glove_pkt = json.dumps(
                    {
                        "side": "right",
                        "seq": 5,
                        "fingers": {"thumb": 0.1, "index": 0.85, "middle": 0.2, "ring": 0.1, "pinky": 0.1},
                        "imu": {"ok": True, "ax": 0.0, "ay": 0.0, "az": 1.0, "gx": 5.0, "gy": -2.0, "gz": 12.0},
                        "shot": True,
                        "motor": 220,
                    }
                ).encode("utf-8")
                tx.sendto(iphone_pkt, ("127.0.0.1", iphone_port))
                tx.sendto(glove_pkt, ("127.0.0.1", glove_port))
                time.sleep(0.08)

                state = self._http_json(base_url, "/api/state")
                self.assertTrue(state["sources"]["face_ok"])
                self.assertTrue(state["sources"]["led_ok"])
                self.assertTrue(state["sources"]["glove_right_ok"])
                self.assertIn("mouse_left", state["engine"]["pressed"])
                self.assertIn("custom_shoot", state["engine"]["active_rules"])
                self.assertIn("latency", state)
                self.assertIn("loop_ms", state["latency"])
                self.assertIn("iphone_rx_hz", state["latency"])
                self.assertIn("glove_right_hz", state["latency"])

                channels_resp = self._http_json(base_url, "/api/channels")
                channel_ids = {c["id"] for c in channels_resp["channels"]}
                self.assertIn("led.dx", channel_ids)
                self.assertIn("led.dy", channel_ids)

                # 4. Emergency stop clears keys & stays dry-run
                estop = self._http_json(base_url, "/api/emergency-stop", method="POST", body={})
                self.assertTrue(estop["stopped"])
                self.assertEqual(estop["output_mode"], "dry-run")

                # 5. Deleting a legacy root game profile (profiles/mapper/<id>.json) succeeds via HTTP DELETE
                legacy_path = Path(tmp) / "legacy_game.json"
                legacy_path.write_text(json.dumps({"name": "Legacy", "action_rules": [], "axis_rules": []}), encoding="utf-8")
                listed_ids = {p["id"] for p in self._http_json(base_url, "/api/profiles")["profiles"]}
                self.assertIn("legacy_game", listed_ids)
                del_resp = self._http_json(base_url, "/api/profiles/legacy_game", method="DELETE")
                self.assertEqual(del_resp["deleted"], "legacy_game")
                self.assertFalse(legacy_path.exists())
            finally:
                tx.close()
                server.shutdown()
                server.server_close()
                runtime.stop()

    def test_direct_ble_ingest_rescan_and_shutdown(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            runtime = MapperRuntime(
                iphone_port=0,
                glove_port=0,
                profiles_dir=Path(tmp),
                output_mode="dry-run",
                enable_ble=False,
            )
            runtime.start()
            server = create_server(runtime, "127.0.0.1", 0)
            web_port = server.server_address[1]
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            base_url = f"http://127.0.0.1:{web_port}"

            try:
                # Feed a decoded BLE packet directly without UDP
                runtime.ingest_glove_dict(
                    {
                        "side": "left",
                        "seq": 3,
                        "fingers": {"thumb": 0.2, "index": 0.9, "middle": 0.1, "ring": 0.1, "pinky": 0.1},
                        "imu": {"ok": True, "ax": 0.0, "ay": 0.0, "az": 1.0, "gx": 0.0, "gy": 0.0, "gz": 120.0},
                        "shot": True,
                        "motor": 220,
                    }
                )
                time.sleep(0.06)

                state = self._http_json(base_url, "/api/state")
                self.assertTrue(state["sources"]["glove_left_ok"])
                self.assertAlmostEqual(state["values"]["glove.left.index"], 0.9, places=2)
                self.assertAlmostEqual(state["values"]["glove.left.gz"], 120.0, places=1)
                self.assertIn("ble", state)

                rescan = self._http_json(base_url, "/api/ble/rescan", method="POST", body={})
                self.assertIn("ble", rescan)

                # Verify clean shutdown via /api/shutdown
                shut = self._http_json(base_url, "/api/shutdown", method="POST", body={})
                self.assertTrue(shut["shutting_down"])
                t.join(timeout=2.0)
                self.assertFalse(t.is_alive())
            finally:
                server.server_close()
                runtime.stop()

    def test_app_mode_separation_and_gesture_toggle(self) -> None:
        desktop_preset = DEFAULT_PROFILES_DIR / "desktop" / "desktop_default.json"
        self.assertTrue(desktop_preset.exists())
        desktop_prof = MapperProfile.from_json_file(desktop_preset)
        self.assertGreaterEqual(len(desktop_prof.action_rules), 4)

        with tempfile.TemporaryDirectory() as tmp:
            runtime = MapperRuntime(
                iphone_port=0,
                glove_port=0,
                profiles_dir=Path(tmp),
                output_mode="dry-run",
                enable_ble=False,
            )
            try:
                # Save distinct profiles in game and desktop modes
                runtime.save_profile_as(
                    "fps_only",
                    {
                        "name": "Game FPS",
                        "action_rules": [
                            {
                                "id": "game_fire",
                                "name": "Fire",
                                "conditions": [{"channel": "glove.right.index", "op": ">=", "value": 0.7}],
                                "outputs": ["f"],
                                "mode": "hold",
                            }
                        ],
                        "axis_rules": [],
                    },
                    mode="game",
                )
                runtime.save_profile_as(
                    "desk_only",
                    {
                        "name": "Desktop Nav",
                        "action_rules": [],
                        "axis_rules": [],
                    },
                    mode="desktop",
                )

                self.assertEqual([p["id"] for p in runtime.list_profiles("game")], ["fps_only"])
                self.assertEqual([p["id"] for p in runtime.list_profiles("desktop")], ["desk_only"])

                # Trigger key 'f' in game mode
                runtime.set_overrides({"glove.right.index": 0.9})
                self.assertIn("f", runtime.get_state_dict()["engine"]["pressed"])

                # Hold dual LEDs close for >= hold_sec -> switches to desktop and releases 'f'
                runtime.configure_mode_toggle(enabled=True, distance_max=0.20, hold_sec=0.5, cooldown_sec=1.0)
                t0 = time.monotonic()
                runtime.set_overrides({"led.distance": 0.12})
                runtime.step_once(now=t0 + 0.05)
                self.assertEqual(runtime.get_state_dict()["app_mode"], "game")
                runtime.step_once(now=t0 + 0.30)
                self.assertGreater(runtime.mode_toggle_dict()["progress"], 0.4)
                runtime.step_once(now=t0 + 0.65)

                st = runtime.get_state_dict()
                self.assertEqual(st["app_mode"], "desktop")
                self.assertEqual(st["active_profile_id"], "desk_only")
                self.assertEqual(st["engine"]["pressed"], [])
                self.assertTrue(st["mode_toggle"]["latched"])

                # Still holding close must NOT toggle right back
                runtime.step_once(now=t0 + 2.0)
                self.assertEqual(runtime.get_state_dict()["app_mode"], "desktop")

                # Release LEDs -> unlatches, then holding again toggles back to game
                runtime.set_overrides({"led.distance": 0.60})
                runtime.step_once(now=t0 + 2.2)
                self.assertFalse(runtime.mode_toggle_dict()["latched"])

                runtime.set_overrides({"led.distance": 0.10})
                runtime.step_once(now=t0 + 2.3)
                runtime.step_once(now=t0 + 3.0)
                self.assertEqual(runtime.get_state_dict()["app_mode"], "game")
                self.assertEqual(runtime.get_state_dict()["active_profile_id"], "fps_only")
            finally:
                runtime.stop()

    def test_custom_gesture_conditions_persist_and_trigger(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            profiles_dir = Path(tmp)
            rt1 = MapperRuntime(
                iphone_port=0,
                glove_port=0,
                profiles_dir=profiles_dir,
                output_mode="dry-run",
                enable_ble=False,
            )
            try:
                cfg = rt1.configure_mode_toggle(
                    enabled=True,
                    hold_sec=0.4,
                    cooldown_sec=1.0,
                    conditions=[
                        {"channel": "glove.right.pinky", "op": ">=", "value": 0.8, "hysteresis": 0.1},
                        {"channel": "face.roll", "op": ">=", "value": 15.0, "hysteresis": 3.0},
                    ],
                )
                self.assertEqual(len(cfg["conditions"]), 2)
                self.assertTrue((profiles_dir / "mode_toggle.json").exists())
            finally:
                rt1.stop()

            # Restart a fresh runtime and verify saved gesture conditions loaded back
            rt2 = MapperRuntime(
                iphone_port=0,
                glove_port=0,
                profiles_dir=profiles_dir,
                output_mode="dry-run",
                enable_ble=False,
            )
            try:
                loaded = rt2.mode_toggle_dict()
                self.assertEqual(len(loaded["conditions"]), 2)
                self.assertEqual(loaded["hold_sec"], 0.4)

                t0 = time.monotonic()
                # Only pinky satisfied -> must NOT switch
                rt2.set_overrides({"glove.right.pinky": 0.9, "face.roll": 0.0})
                rt2.step_once(now=t0 + 0.05)
                rt2.step_once(now=t0 + 0.6)
                self.assertEqual(rt2.get_state_dict()["app_mode"], "game")

                # Both pinky AND face.roll satisfied -> switches to desktop
                rt2.set_overrides({"glove.right.pinky": 0.9, "face.roll": 20.0})
                rt2.step_once(now=t0 + 0.7)
                rt2.step_once(now=t0 + 1.2)
                self.assertEqual(rt2.get_state_dict()["app_mode"], "desktop")
            finally:
                rt2.stop()

    def test_last_session_auto_restore_and_internal_json_exclusion(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            profiles_dir = Path(tmp)
            rt1 = MapperRuntime(
                iphone_port=0,
                glove_port=0,
                profiles_dir=profiles_dir,
                output_mode="dry-run",
                enable_ble=False,
            )
            try:
                rt1.save_profile_as("game_a", {"name": "Game A", "action_rules": [], "axis_rules": []}, mode="game")
                rt1.save_profile_as("game_b", {"name": "Game B", "action_rules": [], "axis_rules": []}, mode="game")
                rt1.save_profile_as("desk_x", {"name": "Desk X", "action_rules": [], "axis_rules": []}, mode="desktop")
                rt1.set_app_mode("desktop", reason="manual")
                rt1.load_profile_by_id("desk_x", mode="desktop")
                self.assertTrue((profiles_dir / "last_session.json").exists())
                # Internal state JSON files must never appear in profile lists
                ids = {p["id"] for p in rt1.list_profiles("game")}
                self.assertNotIn("last_session", ids)
                self.assertNotIn("mode_toggle", ids)
            finally:
                rt1.stop()

            # Restarting with no explicit profile restores last app_mode and active profile
            rt2 = MapperRuntime(
                iphone_port=0,
                glove_port=0,
                profiles_dir=profiles_dir,
                output_mode="dry-run",
                enable_ble=False,
            )
            try:
                st = rt2.get_state_dict()
                self.assertEqual(st["app_mode"], "desktop")
                self.assertEqual(st["active_profile_id"], "desk_x")
            finally:
                rt2.stop()


if __name__ == "__main__":
    unittest.main()
