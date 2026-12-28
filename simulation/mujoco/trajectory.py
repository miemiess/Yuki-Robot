"""Resample 500 Hz MuJoCo world transforms for 60 fps kinematic playback."""

from __future__ import annotations

import math
from dataclasses import dataclass

PHYSICS_HZ = 500
FPS = 60
DT = 1 / PHYSICS_HZ


@dataclass(frozen=True)
class Pose:
    position_m: tuple[float, ...]
    quaternion_wxyz: tuple[float, ...]


@dataclass(frozen=True)
class State:
    chassis: Pose
    tray: Pose
    tray_roll_rad: float
    wheel_angles_rad: tuple[float, float]
    obstacle: Pose
    obstacle_released: bool


def _linear(a, b, fraction):
    return a + fraction * (b - a)


def _normalize(quaternion):
    length = math.hypot(*quaternion)
    return tuple(value / length for value in quaternion)


def _short_arc(reference, quaternion):
    if sum(a * b for a, b in zip(reference, quaternion)) < 0:
        return tuple(-value for value in quaternion)
    return quaternion


def _slerp(a, b, fraction):
    a = _normalize(a)
    b = _short_arc(a, _normalize(b))
    dot = min(1.0, sum(x * y for x, y in zip(a, b)))
    if dot > 0.9995:
        return _normalize(tuple(_linear(x, y, fraction) for x, y in zip(a, b)))
    angle = math.acos(dot)
    denominator = math.sin(angle)
    first = math.sin((1 - fraction) * angle) / denominator
    second = math.sin(fraction * angle) / denominator
    return _normalize(tuple(first * x + second * y for x, y in zip(a, b)))


def _pose(a, b, fraction, previous):
    position = tuple(_linear(x, y, fraction) for x, y in zip(a.position_m, b.position_m))
    quaternion = _slerp(a.quaternion_wxyz, b.quaternion_wxyz, fraction)
    if previous is not None:
        quaternion = _short_arc(previous["quaternion_wxyz"], quaternion)
    return {"position_m": position, "quaternion_wxyz": quaternion}


def export_trajectory(states, controller, seed):
    """Each input state is on the integer physics grid, starting at zero."""
    if not states:
        raise ValueError("expected at least the initial physics state")
    last = len(states) - 1
    frames = []
    previous = {}
    for index in range(last * FPS // PHYSICS_HZ + 1):
        step, remainder = divmod(index * PHYSICS_HZ, FPS)
        a, b = states[step], states[min(step + 1, last)]
        fraction = remainder / FPS
        # The obstacle pose is discontinuous at release. Keep the parked
        # transform until the first frame on or after the release tick.
        obstacle_end = b.obstacle if a.obstacle_released == b.obstacle_released else a.obstacle
        frame = {
            "frame": index,
            "time_s": index / FPS,
            "chassis": _pose(a.chassis, b.chassis, fraction, previous.get("chassis")),
            "tray": _pose(a.tray, b.tray, fraction, previous.get("tray")),
            "tray_roll_rad": _linear(a.tray_roll_rad, b.tray_roll_rad, fraction),
            # MuJoCo unlimited hinge qpos is already an unwrapped angle.
            "wheel_angles_rad": {
                name: _linear(x, y, fraction)
                for name, x, y in zip(("left", "right"), a.wheel_angles_rad, b.wheel_angles_rad)
            },
            "obstacle": {
                **_pose(a.obstacle, obstacle_end, fraction, previous.get("obstacle")),
                "released": a.obstacle_released,
            },
        }
        frames.append(frame)
        previous = frame
    return {
        "schema": "yuki.mujoco.trajectory.v1",
        "fps": FPS,
        "physics_hz": PHYSICS_HZ,
        "controller": controller,
        "seed": seed,
        "coordinates": "right-handed, +X forward at start, +Y left, +Z up",
        "units": {"time": "s", "position": "m", "angle": "rad"},
        "frames": frames,
    }
