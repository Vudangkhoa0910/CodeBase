"""Scenario definitions for LKA fusion simulation.

Each scenario is a generator that yields one dict per fusion tick, describing
what the fake SUMTN + servo publishers should feed into FusionState at that
instant. This lets us drive the exact same scenario set from two places:

* ``offline_runner.py`` — pure-Python, runs in pytest / CI / laptop. Fastest
  feedback, asserts on the FusionResult stream directly.
* ROS sim publishers — wrap the generator in a ``rclpy`` timer so the full
  ROS graph (topics, QoS, param loading) is exercised on-robot.

A scenario dict has these keys (all optional — missing keys mean "unchanged"):

    ai_angular:  float  — SUMTN angular.z
    ai_linear:   float  — SUMTN linear.x
    corr_raw:    float  — /lateral_servo_correction angular.z
    err_px:      float  — from /lateral_servo_status
    confidence:  float  — derived from rows/target
    high_cmd:    int    — 0 FWD / 1 RIGHT / 2 LEFT
    enable_lka:  bool   — /lka_enable
    stamp_offset:float  — seconds from scenario start (auto-increments if absent)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Iterator


@dataclass
class ScenarioTick:
    t: float                    # sim-time (seconds from start)
    ai_angular: float = 0.0
    ai_linear: float = 0.5
    corr_raw: float = 0.0
    err_px: float = 0.0
    confidence: float = 1.0
    high_cmd: int = 0           # HIGH_CMD_FWD
    enable_lka: bool = True


Scenario = Callable[[float, float], Iterator[ScenarioTick]]
# signature: (duration_s, hz) -> iterator of ticks


# ── Helpers ──────────────────────────────────────────────────────────────────


def _ticks(duration: float, hz: float) -> Iterator[float]:
    dt = 1.0 / hz
    n = int(duration * hz)
    for i in range(n):
        yield i * dt


# ── Individual scenarios ─────────────────────────────────────────────────────


def straight_right_edge_drift(duration: float = 3.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Happy path: robot drifting left of target, servo commands small right nudge.

    Expect: fusion applies correction, AI angular is small, final output is
    AI + positive offset (turning right back toward the right edge).
    """
    for t in _ticks(duration, hz):
        # SUMTN thinks "go mostly straight"
        ai_ang = 0.02 * math.sin(0.5 * t)
        yield ScenarioTick(
            t=t,
            ai_angular=ai_ang,
            ai_linear=0.5,
            corr_raw=0.6,           # servo wants positive (right) correction
            err_px=150.0,           # outside deadband
            confidence=0.95,
            high_cmd=0,
            enable_lka=True,
        )


def deadband_mute(duration: float = 3.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Err_px inside deadband → fusion must mask even though servo shouts."""
    for t in _ticks(duration, hz):
        yield ScenarioTick(
            t=t,
            ai_angular=0.05,
            corr_raw=0.8,           # loud servo
            err_px=40.0,            # <80 deadband → masked
            confidence=0.95,
        )


def low_confidence_mute(duration: float = 3.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Detector rows too low → confidence below threshold → mask."""
    for t in _ticks(duration, hz):
        yield ScenarioTick(
            t=t,
            ai_angular=0.05,
            corr_raw=0.8,
            err_px=200.0,
            confidence=0.3,         # < 0.6 threshold
        )


def turn_command_mute(duration: float = 3.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Planner issues RIGHT turn → fusion must hand lateral fully back to AI."""
    for t in _ticks(duration, hz):
        yield ScenarioTick(
            t=t,
            ai_angular=0.4,         # AI is actively turning
            corr_raw=0.5,
            err_px=200.0,
            confidence=0.95,
            high_cmd=1,             # RIGHT
        )


def kill_switch_mute(duration: float = 3.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Operator disabled LKA → zero offset regardless of all other inputs."""
    for t in _ticks(duration, hz):
        yield ScenarioTick(
            t=t,
            ai_angular=0.05,
            corr_raw=0.8,
            err_px=200.0,
            confidence=0.95,
            enable_lka=False,
        )


def stale_correction(duration: float = 3.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Servo stops publishing at t=1.0s → fusion must mark STALE after timeout.

    We emulate staleness by emitting a sentinel `corr_raw=None`-equivalent via
    the ``skip_corr`` flag handled in the runner.
    """
    dt = 1.0 / hz
    n = int(duration * hz)
    for i in range(n):
        t = i * dt
        tick = ScenarioTick(
            t=t,
            ai_angular=0.05,
            corr_raw=0.6,
            err_px=200.0,
            confidence=0.95,
        )
        # Runner will freeze corr_stamp after this point
        yield tick


def mask_then_recover(duration: float = 4.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Two seconds masked via kill-switch, then re-enabled. EMA must decay to 0
    during mask and ramp back up after recovery — no discontinuity."""
    for t in _ticks(duration, hz):
        masked = t < 2.0
        yield ScenarioTick(
            t=t,
            ai_angular=0.05,
            corr_raw=0.6,
            err_px=200.0,
            confidence=0.95,
            enable_lka=not masked,
        )


def clip_saturation(duration: float = 2.0, hz: float = 30.0) -> Iterator[ScenarioTick]:
    """Servo shouts at max — offset should saturate at ±max_correction, never
    exceed it."""
    for t in _ticks(duration, hz):
        yield ScenarioTick(
            t=t,
            ai_angular=0.0,
            corr_raw=5.0,           # huge — would be +0.90 pre-clip at k=0.18
            err_px=300.0,
            confidence=0.95,
        )


SCENARIOS: dict[str, Scenario] = {
    "straight_right_edge_drift": straight_right_edge_drift,
    "deadband_mute": deadband_mute,
    "low_confidence_mute": low_confidence_mute,
    "turn_command_mute": turn_command_mute,
    "kill_switch_mute": kill_switch_mute,
    "stale_correction": stale_correction,
    "mask_then_recover": mask_then_recover,
    "clip_saturation": clip_saturation,
}
