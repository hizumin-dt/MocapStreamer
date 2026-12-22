#!/usr/bin/env python3
"""Unit tests for the JSON-driven Motion-to-Keyboard combo engine."""

import pathlib
import unittest

from key_binder import BindingProfile, DryRunBackend, KeyBinderEngine
from mocap_receiver import FaceData, HandData, MotionFrame


def make_frame(
    yaw: float = 0.0,
    pitch: float = 0.0,
    roll: float = 0.0,
    right: HandData | None = None,
    left: HandData | None = None,
) -> MotionFrame:
    hands = tuple(h for h in (left, right) if h is not None)
    return MotionFrame(
        version=1,
        seq=1,
        ts=1.0,
        camera_fps=60.0,
        face=FaceData(detected=True, yaw=yaw, pitch=pitch, roll=roll, x=0.5, y=0.5, size=0.3, conf=0.99),
        hands=hands,
    )


def make_hand(side: str, x: float = 0.5, y: float = 0.5, pinch: float = 0.0, openness: float = 0.5) -> HandData:
    return HandData(
        side=side,
        x=x,
        y=y,
        wrist_x=x,
        wrist_y=min(1.0, y + 0.12),
        size=0.14,
        pinch=pinch,
        openness=openness,
        conf=0.95,
    )


PROFILES_DIR = pathlib.Path(__file__).parent / "profiles"


class KeyBinderTests(unittest.TestCase):
    def test_load_both_sample_profiles(self) -> None:
        for name in ("fps_action.json", "racing.json"):
            profile = BindingProfile.from_json_file(PROFILES_DIR / name)
            self.assertGreater(len(profile.rules), 0)

    def test_combo_suppression_overrides_single_rules(self) -> None:
        profile = BindingProfile.from_json_file(PROFILES_DIR / "fps_action.json")
        backend = DryRunBackend()
        engine = KeyBinderEngine(profile, backend)

        # Combo: face.yaw_right + hand.right.pinch => shift + d (suppresses move_right & action_pinch)
        pressed = engine.update(make_frame(yaw=20.0, right=make_hand("right", pinch=0.8)), now=1.0)
        self.assertEqual(pressed, {"shift", "d"})
        self.assertNotIn("e", pressed)

        # Releasing pinch falls back to move_right (d only)
        pressed = engine.update(make_frame(yaw=20.0, right=make_hand("right", pinch=0.1)), now=1.1)
        self.assertEqual(pressed, {"d"})

    def test_hysteresis_prevents_chatter(self) -> None:
        profile = BindingProfile.from_json_file(PROFILES_DIR / "fps_action.json")
        backend = DryRunBackend()
        engine = KeyBinderEngine(profile, backend)

        # On threshold for yaw_deg is 15.0, off threshold is 15.0 * 0.72 = 10.8
        self.assertEqual(engine.update(make_frame(yaw=14.0), now=1.0), set())
        self.assertEqual(engine.update(make_frame(yaw=16.0), now=1.1), {"d"})
        # Dropping slightly below 15.0 stays active because of hysteresis
        self.assertEqual(engine.update(make_frame(yaw=12.0), now=1.2), {"d"})
        # Dropping below 10.8 releases the key
        self.assertEqual(engine.update(make_frame(yaw=9.0), now=1.3), set())

    def test_tap_mode_releases_after_duration(self) -> None:
        profile = BindingProfile.from_json_file(PROFILES_DIR / "fps_action.json")
        backend = DryRunBackend()
        engine = KeyBinderEngine(profile, backend)

        both_up = make_frame(
            left=make_hand("left", x=0.25, y=0.2),
            right=make_hand("right", x=0.75, y=0.2),
        )
        # Rising edge triggers space tap (tap_ms = 100)
        self.assertEqual(engine.update(both_up, now=2.00), {"space"})
        self.assertEqual(engine.update(both_up, now=2.05), {"space"})
        self.assertEqual(engine.update(both_up, now=2.12), set())

    def test_racing_combo_profile(self) -> None:
        profile = BindingProfile.from_json_file(PROFILES_DIR / "racing.json")
        backend = DryRunBackend()
        engine = KeyBinderEngine(profile, backend)

        frame = make_frame(
            pitch=15.0,
            roll=-18.0,
            right=make_hand("right", pinch=0.85, openness=0.85),
            left=make_hand("left", openness=0.10),
        )
        pressed = engine.update(frame, now=1.0)
        self.assertEqual(pressed, {"a", "w", "s", "space"})

    def test_uinput_key_map_covers_common_keys(self) -> None:
        import types
        from key_binder import UInputBackend

        fake_ecodes = types.SimpleNamespace(
            KEY_SPACE=57, KEY_ENTER=28, KEY_ESC=1, KEY_TAB=15,
            KEY_LEFTSHIFT=42, KEY_RIGHTSHIFT=54, KEY_LEFTCTRL=29, KEY_RIGHTCTRL=97,
            KEY_LEFTALT=56, KEY_RIGHTALT=100, KEY_UP=103, KEY_DOWN=108,
            KEY_LEFT=105, KEY_RIGHT=106, KEY_BACKSPACE=14, KEY_DELETE=111,
            KEY_HOME=102, KEY_END=107, KEY_PAGEUP=104, KEY_PAGEDOWN=109,
        )
        for i, ch in enumerate("ABCDEFGHIJKLMNOPQRSTUVWXYZ"):
            setattr(fake_ecodes, f"KEY_{ch}", 200 + i)
        for i in range(10):
            setattr(fake_ecodes, f"KEY_{i}", 300 + i)
        for i in range(1, 13):
            setattr(fake_ecodes, f"KEY_F{i}", 400 + i)

        key_map = UInputBackend._build_key_map(fake_ecodes)
        for required in ("w", "a", "s", "d", "q", "e", "shift", "ctrl", "space", "f1", "f12", "0", "9"):
            self.assertIn(required, key_map)


if __name__ == "__main__":
    unittest.main(verbosity=2)
