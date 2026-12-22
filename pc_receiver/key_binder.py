#!/usr/bin/env python3
"""
Motion-to-Keyboard Combo Engine for MocapStreamer.

Maps combinations of face orientation and hand poses from MocapStreamer UDP frames
to keyboard key presses (hold or tap) using JSON game profiles.

Features:
- Combination rules (`all_of`): require multiple motions at once (e.g. face tilt + hand pinch)
- Hysteresis (on/off margins) to prevent key chatter near thresholds
- `hold` mode (key held while combo is active) and `tap` mode (pulse on trigger edge)
- Safe dry-run mode by default; pass `--send-keys` (requires `pynput`) to emit real OS keys

Usage:
    # Dry-run preview (no real key presses sent)
    python3 key_binder.py --profile profiles/fps_action.json

    # Live OS keyboard output (pip install pynput)
    python3 key_binder.py --profile profiles/fps_action.json --send-keys
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional, Protocol

from mocap_receiver import MotionFrame, MocapReceiver, format_ip_candidates


# ---------------------------------------------------------------------------
# Key Output Backends
# ---------------------------------------------------------------------------


class KeyBackend(Protocol):
    def key_down(self, key: str) -> None: ...
    def key_up(self, key: str) -> None: ...
    def close(self) -> None: ...


class DryRunBackend:
    """Prints key transitions to stdout without sending OS keyboard events."""

    def __init__(self) -> None:
        self.pressed: set[str] = set()
        self.events: list[tuple[str, str]] = []

    def key_down(self, key: str) -> None:
        if key not in self.pressed:
            self.pressed.add(key)
            self.events.append(("down", key))
            print(f"[KEY DOWN] {key}")

    def key_up(self, key: str) -> None:
        if key in self.pressed:
            self.pressed.discard(key)
            self.events.append(("up", key))
            print(f"[KEY UP  ] {key}")

    def close(self) -> None:
        for key in list(self.pressed):
            self.key_up(key)


class PynputBackend:
    """Sends real OS keyboard events via pynput (Windows / macOS / Linux X11)."""

    def __init__(self) -> None:
        try:
            from pynput.keyboard import Controller, Key  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "pynput がインストールされていません。`pip install pynput` を実行してください。"
            ) from exc
        self._controller = Controller()
        self._special_keys = {
            "space": Key.space,
            "enter": Key.enter,
            "return": Key.enter,
            "esc": Key.esc,
            "escape": Key.esc,
            "tab": Key.tab,
            "shift": Key.shift,
            "lshift": Key.shift_l,
            "rshift": Key.shift_r,
            "ctrl": Key.ctrl,
            "lctrl": Key.ctrl_l,
            "rctrl": Key.ctrl_r,
            "alt": Key.alt,
            "up": Key.up,
            "down": Key.down,
            "left": Key.left,
            "right": Key.right,
            "backspace": Key.backspace,
        }
        self.pressed: set[str] = set()

    def _resolve(self, key_name: str):
        lower = key_name.lower()
        return self._special_keys.get(lower, lower)

    def key_down(self, key: str) -> None:
        if key not in self.pressed:
            self.pressed.add(key)
            self._controller.press(self._resolve(key))

    def key_up(self, key: str) -> None:
        if key in self.pressed:
            self.pressed.discard(key)
            self._controller.release(self._resolve(key))

    def close(self) -> None:
        for key in list(self.pressed):
            self.key_up(key)


class UInputBackend:
    """
    Kernel-level virtual keyboard backend via Linux /dev/uinput (python-evdev).
    Works natively on Arch Linux KDE Plasma Wayland & X11 with sub-millisecond latency.
    """

    def __init__(self, device_name: str = "MocapStreamer Virtual Keyboard") -> None:
        try:
            from evdev import UInput, ecodes  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "python-evdev がインストールされていません。"
                "Arch Linux では `sudo pacman -S python-evdev` を実行してください。"
            ) from exc

        self._ecodes = ecodes
        self._key_map: dict[str, int] = self._build_key_map(ecodes)
        # Register only standard keyboard keys needed for games
        unique_codes = sorted(set(self._key_map.values()))
        self._ui = UInput({ecodes.EV_KEY: unique_codes}, name=device_name)
        self.pressed: set[str] = set()

    @staticmethod
    def _build_key_map(ecodes) -> dict[str, int]:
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

    def _resolve(self, key_name: str) -> int:
        lower = key_name.lower()
        code = self._key_map.get(lower)
        if code is None:
            raise ValueError(f"Unsupported uinput key name: {key_name!r}")
        return code

    def key_down(self, key: str) -> None:
        if key not in self.pressed:
            code = self._resolve(key)
            self.pressed.add(key)
            self._ui.write(self._ecodes.EV_KEY, code, 1)
            self._ui.syn()

    def key_up(self, key: str) -> None:
        if key in self.pressed:
            code = self._resolve(key)
            self.pressed.discard(key)
            self._ui.write(self._ecodes.EV_KEY, code, 0)
            self._ui.syn()

    def close(self) -> None:
        for key in list(self.pressed):
            self.key_up(key)
        self._ui.close()


# ---------------------------------------------------------------------------
# Motion Condition Evaluator (with Hysteresis)
# ---------------------------------------------------------------------------


def _eval_threshold(
    value: float,
    on_threshold: float,
    off_threshold: float,
    currently_active: bool,
    greater_than: bool = True,
) -> bool:
    if greater_than:
        return (value >= off_threshold) if currently_active else (value >= on_threshold)
    return (value <= off_threshold) if currently_active else (value <= on_threshold)


def evaluate_condition(
    name: str,
    frame: Optional[MotionFrame],
    currently_active: bool,
    thresholds: dict[str, float],
) -> bool:
    """Evaluate a named atomic motion condition against a MotionFrame."""
    if frame is None:
        return False

    yaw_on = thresholds.get("yaw_deg", 15.0)
    yaw_off = yaw_on * 0.72
    pitch_on = thresholds.get("pitch_deg", 12.0)
    pitch_off = pitch_on * 0.72
    roll_on = thresholds.get("roll_deg", 15.0)
    roll_off = roll_on * 0.72
    pinch_on = thresholds.get("pinch", 0.65)
    pinch_off = pinch_on - 0.15
    fist_on = thresholds.get("fist_openness", 0.25)
    fist_off = fist_on + 0.12
    open_on = thresholds.get("open_openness", 0.75)
    open_off = open_on - 0.12
    hand_edge_low = thresholds.get("hand_edge_low", 0.32)
    hand_edge_high = thresholds.get("hand_edge_high", 0.68)
    edge_margin = 0.06
    clap_dist = thresholds.get("clap_distance", 0.18)

    f = frame.face
    right = frame.hand("right")
    left = frame.hand("left")

    # Face orientation conditions
    if f.detected:
        if name == "face.yaw_right":
            return _eval_threshold(f.yaw, yaw_on, yaw_off, currently_active, True)
        if name == "face.yaw_left":
            return _eval_threshold(f.yaw, -yaw_on, -yaw_off, currently_active, False)
        if name == "face.pitch_up":
            return _eval_threshold(f.pitch, pitch_on, pitch_off, currently_active, True)
        if name == "face.pitch_down":
            return _eval_threshold(f.pitch, -pitch_on, -pitch_off, currently_active, False)
        if name == "face.roll_right":
            return _eval_threshold(f.roll, roll_on, roll_off, currently_active, True)
        if name == "face.roll_left":
            return _eval_threshold(f.roll, -roll_on, -roll_off, currently_active, False)
    elif name.startswith("face."):
        return False

    # Two-hand combined conditions
    if name == "hands.both_present":
        return right is not None and left is not None
    if name == "hands.both_up":
        if right is None or left is None:
            return False
        limit = (hand_edge_low + edge_margin) if currently_active else hand_edge_low
        return right.y <= limit and left.y <= limit
    if name == "hands.near":
        if right is None or left is None:
            return False
        dist = math.hypot(right.x - left.x, right.y - left.y)
        off = clap_dist + 0.06
        return _eval_threshold(dist, clap_dist, off, currently_active, False)

    # Single-hand conditions: hand.<side>.<action>
    if name.startswith("hand."):
        parts = name.split(".")
        if len(parts) != 3:
            raise ValueError(f"Unknown condition format: {name!r}")
        _, side, action = parts
        hand = right if side == "right" else left if side == "left" else None
        if hand is None:
            return False

        if action == "present":
            return True
        if action == "pinch":
            return _eval_threshold(hand.pinch, pinch_on, pinch_off, currently_active, True)
        if action == "fist":
            return _eval_threshold(hand.openness, fist_on, fist_off, currently_active, False)
        if action == "open":
            return _eval_threshold(hand.openness, open_on, open_off, currently_active, True)
        if action == "up":
            return _eval_threshold(hand.y, hand_edge_low, hand_edge_low + edge_margin, currently_active, False)
        if action == "down":
            return _eval_threshold(hand.y, hand_edge_high, hand_edge_high - edge_margin, currently_active, True)
        if action == "left":
            return _eval_threshold(hand.x, hand_edge_low, hand_edge_low + edge_margin, currently_active, False)
        if action == "right":
            return _eval_threshold(hand.x, hand_edge_high, hand_edge_high - edge_margin, currently_active, True)

    raise ValueError(f"Unknown motion condition: {name!r}")


# ---------------------------------------------------------------------------
# Rule / Profile Models & Combo Engine
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class KeyRule:
    id: str
    all_of: tuple[str, ...]
    keys: tuple[str, ...]
    mode: str = "hold"         # "hold" or "tap"
    tap_ms: int = 80
    cooldown_ms: int = 250
    description: str = ""
    suppresses: tuple[str, ...] = field(default_factory=tuple)

    @classmethod
    def from_dict(cls, data: dict) -> "KeyRule":
        return cls(
            id=str(data["id"]),
            all_of=tuple(str(c) for c in data["all_of"]),
            keys=tuple(str(k) for k in data["keys"]),
            mode=str(data.get("mode", "hold")),
            tap_ms=int(data.get("tap_ms", 80)),
            cooldown_ms=int(data.get("cooldown_ms", 250)),
            description=str(data.get("description", "")),
            suppresses=tuple(str(s) for s in data.get("suppresses", [])),
        )


@dataclass(frozen=True)
class BindingProfile:
    name: str
    thresholds: dict[str, float]
    rules: tuple[KeyRule, ...]

    @classmethod
    def from_json_file(cls, path: str | Path) -> "BindingProfile":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(
            name=str(data.get("name", Path(path).stem)),
            thresholds={k: float(v) for k, v in (data.get("thresholds") or {}).items()},
            rules=tuple(KeyRule.from_dict(r) for r in data.get("rules", [])),
        )


class KeyBinderEngine:
    """Evaluates combo rules per frame and dispatches ref-counted key down/up events."""

    def __init__(self, profile: BindingProfile, backend: KeyBackend) -> None:
        self.profile = profile
        self.backend = backend

        self._condition_state: dict[str, bool] = {}
        self._rule_active: dict[str, bool] = {}
        self._last_tap_at: dict[str, float] = {}
        self._tap_release_at: dict[tuple[str, str], float] = {}
        self._held_keys: set[str] = set()
        # Precompute unique condition names once so update() allocates no condition set per frame
        needed: set[str] = set()
        for rule in self.profile.rules:
            needed.update(rule.all_of)
        self._needed_conditions: tuple[str, ...] = tuple(needed)

    def update(self, frame: Optional[MotionFrame], now: Optional[float] = None) -> set[str]:
        """Process one MotionFrame and return the set of currently pressed keys."""
        ts = time.monotonic() if now is None else now

        # 1. Update atomic condition states (with hysteresis)
        for cond in self._needed_conditions:
            prev = self._condition_state.get(cond, False)
            self._condition_state[cond] = evaluate_condition(
                cond, frame, prev, self.profile.thresholds
            )

        # 2. Evaluate rules and collect suppressed rule IDs
        matched: dict[str, bool] = {}
        suppressed: set[str] = set()
        for rule in self.profile.rules:
            is_match = all(self._condition_state.get(c, False) for c in rule.all_of)
            matched[rule.id] = is_match
            if is_match:
                suppressed.update(rule.suppresses)

        # 3. Compute desired held keys for this tick
        desired_keys: set[str] = set()

        for rule in self.profile.rules:
            was_active = self._rule_active.get(rule.id, False)
            now_active = matched[rule.id] and (rule.id not in suppressed)
            self._rule_active[rule.id] = now_active

            if rule.mode == "hold":
                if now_active:
                    desired_keys.update(rule.keys)
            elif rule.mode == "tap":
                if now_active and not was_active:
                    last_tap = self._last_tap_at.get(rule.id, -1e9)
                    if (ts - last_tap) * 1000.0 >= rule.cooldown_ms:
                        self._last_tap_at[rule.id] = ts
                        release_at = ts + rule.tap_ms / 1000.0
                        for key in rule.keys:
                            self._tap_release_at[(rule.id, key)] = release_at

        # Add active tap pulses and prune expired ones
        expired_taps = []
        for token, release_at in self._tap_release_at.items():
            if ts < release_at:
                desired_keys.add(token[1])
            else:
                expired_taps.append(token)
        for token in expired_taps:
            del self._tap_release_at[token]

        # 4. Emit diff transitions
        for key in sorted(self._held_keys - desired_keys):
            self.backend.key_up(key)
        for key in sorted(desired_keys - self._held_keys):
            self.backend.key_down(key)

        self._held_keys = desired_keys
        return set(self._held_keys)

    def next_timeout(self, default_sec: float = 0.1, now: Optional[float] = None) -> float:
        """Return seconds until the next pending tap release (or default_sec)."""
        if not self._tap_release_at:
            return default_sec
        ts = time.monotonic() if now is None else now
        earliest = min(self._tap_release_at.values())
        return max(0.0, min(default_sec, earliest - ts))

    def release_all(self) -> None:
        for key in sorted(self._held_keys):
            self.backend.key_up(key)
        self._held_keys.clear()
        self._tap_release_at.clear()


def main() -> None:
    parser = argparse.ArgumentParser(description="MocapStreamer -> Keyboard combo binder")
    parser.add_argument("--profile", required=True, help="Path to JSON profile (e.g. profiles/fps_action.json)")
    parser.add_argument("--port", type=int, default=9000, help="UDP port (default: 9000)")
    parser.add_argument(
        "--stale-sec",
        type=float,
        default=0.4,
        help="Auto-release keys if no UDP packet arrives within this duration (default: 0.4s)",
    )
    parser.add_argument(
        "--backend",
        choices=("dry-run", "uinput", "pynput"),
        default=None,
        help="Keyboard output backend (default: dry-run, or uinput when --send-keys is passed)",
    )
    parser.add_argument(
        "--send-keys",
        action="store_true",
        help="Shorthand to emit real OS keys (uses uinput on Linux)",
    )
    args = parser.parse_args()

    selected = args.backend
    if selected is None:
        selected = "uinput" if args.send_keys else "dry-run"

    profile = BindingProfile.from_json_file(args.profile)
    if selected == "uinput":
        backend: KeyBackend = UInputBackend()
        mode_label = "LIVE uinput (/dev/uinput)"
    elif selected == "pynput":
        backend = PynputBackend()
        mode_label = "LIVE pynput"
    else:
        backend = DryRunBackend()
        mode_label = "DRY-RUN (ログ表示のみ)"
    engine = KeyBinderEngine(profile, backend)

    print("=" * 68)
    print(f" Profile : {profile.name} ({len(profile.rules)} rules)")
    print(f" Mode    : {mode_label} (event-driven low latency)")
    print(f" Listen  : 0.0.0.0:{args.port}")
    print(" iPhone入力用IP候補:")
    print(format_ip_candidates())
    print(" Ctrl+C で停止")
    print("=" * 68)

    frame_event = threading.Event()
    with MocapReceiver(port=args.port, on_frame=lambda _frame: frame_event.set()) as rx:
        try:
            while True:
                wait_sec = engine.next_timeout(default_sec=min(0.1, args.stale_sec))
                frame_event.wait(timeout=wait_sec)
                frame_event.clear()
                frame = rx.latest(max_age_sec=args.stale_sec)
                engine.update(frame)
        except KeyboardInterrupt:
            print("\nStopping and releasing keys...")
        finally:
            engine.release_all()
            backend.close()


if __name__ == "__main__":
    main()
