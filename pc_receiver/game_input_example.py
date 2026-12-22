#!/usr/bin/env python3
"""
Example game-control mapper converting MocapStreamer UDP frames into normalized
analog axes and trigger/grab states ready for Pygame, Godot, Unity, or input injection.

Run live preview:
    python3 game_input_example.py --port 9000
"""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass
from typing import Optional

from mocap_receiver import MotionFrame, MocapReceiver, get_local_ip


def apply_deadzone(value: float, deadzone: float = 0.08) -> float:
    """Apply radial-like linear deadzone and rescale remaining range to [-1, 1]."""
    clamped = max(-1.0, min(1.0, value))
    if abs(clamped) < deadzone:
        return 0.0
    sign = 1.0 if clamped > 0 else -1.0
    return sign * (abs(clamped) - deadzone) / (1.0 - deadzone)


@dataclass(frozen=True, slots=True)
class GameControlState:
    # Head-driven camera / steering axes in [-1.0, +1.0]
    look_x: float = 0.0       # +1 = right, -1 = left (from face yaw)
    look_y: float = 0.0       # +1 = up,    -1 = down (from face pitch)
    lean: float = 0.0         # +1 = tilt right, -1 = tilt left (from face roll)

    # Primary hand cursor / aim in [-1.0, +1.0] (center = 0,0)
    aim_x: float = 0.0
    aim_y: float = 0.0
    hand_active: bool = False

    # Binary gesture actions
    pinch_right: bool = False
    pinch_left: bool = False
    fist_right: bool = False
    fist_left: bool = False


class GameControlMapper:
    """Maps raw MotionFrame data into clean, deadzoned game controller inputs."""

    def __init__(
        self,
        yaw_max_deg: float = 30.0,
        pitch_max_deg: float = 22.0,
        roll_max_deg: float = 25.0,
        pinch_threshold: float = 0.65,
        fist_openness_threshold: float = 0.25,
    ) -> None:
        self.yaw_max_deg = yaw_max_deg
        self.pitch_max_deg = pitch_max_deg
        self.roll_max_deg = roll_max_deg
        self.pinch_threshold = pinch_threshold
        self.fist_openness_threshold = fist_openness_threshold

    def map_frame(self, frame: Optional[MotionFrame]) -> GameControlState:
        if frame is None:
            return GameControlState()

        look_x = 0.0
        look_y = 0.0
        lean = 0.0
        if frame.face.detected:
            look_x = apply_deadzone(frame.face.yaw / self.yaw_max_deg, deadzone=0.10)
            look_y = apply_deadzone(frame.face.pitch / self.pitch_max_deg, deadzone=0.10)
            lean = apply_deadzone(frame.face.roll / self.roll_max_deg, deadzone=0.12)

        right = frame.hand("right")
        left = frame.hand("left")
        primary = right or left or (frame.hands[0] if frame.hands else None)

        aim_x = 0.0
        aim_y = 0.0
        if primary is not None:
            aim_x = apply_deadzone((primary.x - 0.5) * 2.0, deadzone=0.05)
            aim_y = apply_deadzone((0.5 - primary.y) * 2.0, deadzone=0.05)  # +1 = up

        return GameControlState(
            look_x=look_x,
            look_y=look_y,
            lean=lean,
            aim_x=aim_x,
            aim_y=aim_y,
            hand_active=primary is not None,
            pinch_right=bool(right and right.pinch >= self.pinch_threshold),
            pinch_left=bool(left and left.pinch >= self.pinch_threshold),
            fist_right=bool(right and right.openness <= self.fist_openness_threshold),
            fist_left=bool(left and left.openness <= self.fist_openness_threshold),
        )


def bar(value: float, width: int = 11) -> str:
    """Render an ASCII bipolar gauge for [-1, +1]."""
    half = width // 2
    pos = int(round((max(-1.0, min(1.0, value)) + 1.0) * half))
    chars = ["-"] * width
    chars[half] = "|"
    chars[max(0, min(width - 1, pos))] = "#"
    return "[" + "".join(chars) + "]"


def main() -> None:
    parser = argparse.ArgumentParser(description="Game control mapping preview")
    parser.add_argument("--port", type=int, default=9000, help="UDP port (default: 9000)")
    args = parser.parse_args()

    mapper = GameControlMapper()
    print(f"Listening on {get_local_ip()}:{args.port} — Move face/hands on iPhone (Ctrl+C to quit)")

    with MocapReceiver(port=args.port) as rx:
        try:
            while True:
                ctrl = mapper.map_frame(rx.latest(max_age_sec=0.5))
                print(
                    f"\rLOOK X:{bar(ctrl.look_x)} Y:{bar(ctrl.look_y)} LEAN:{bar(ctrl.lean)} | "
                    f"AIM({ctrl.aim_x:+.2f},{ctrl.aim_y:+.2f}) | "
                    f"PINCH L:{int(ctrl.pinch_left)} R:{int(ctrl.pinch_right)} "
                    f"FIST L:{int(ctrl.fist_left)} R:{int(ctrl.fist_right)}  ",
                    end="",
                    flush=True,
                )
                time.sleep(1.0 / 30.0)
        except KeyboardInterrupt:
            print("\nDone.")


if __name__ == "__main__":
    main()
