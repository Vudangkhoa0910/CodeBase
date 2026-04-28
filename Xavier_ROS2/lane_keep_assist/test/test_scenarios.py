"""End-to-end scenario tests — drive FusionState through a full time-series
and assert on the stream of FusionResults.

These are slower than the guard-by-guard tests in test_fusion.py but catch
bugs those can't: EMA interaction across many ticks, slew-rate convergence,
mask-then-recover without discontinuity, etc.
"""

from __future__ import annotations

from lane_keep_assist.fusion import FusionConfig, MaskReason
from lane_keep_assist.offline_runner import run, summarize


CFG = FusionConfig()  # production defaults


def _mask_fraction(trace, reason: MaskReason) -> float:
    if not trace:
        return 0.0
    return sum(1 for r in trace if r.result.mask_reason is reason) / len(trace)


# ── Happy path ───────────────────────────────────────────────────────────────


def test_straight_drift_applies_bounded_correction() -> None:
    trace = run("straight_right_edge_drift")
    s = summarize(trace)
    # EMA warm-up aside, most ticks should be unmasked.
    assert _mask_fraction(trace, MaskReason.NONE) > 0.95
    # Offset never exceeds max_correction invariant.
    assert s["max_abs_offset"] <= CFG.max_correction + 1e-6
    # Output should be bounded too (ai + offset, slew-limited).
    assert abs(s["final_angular_out"]) < 0.4


# ── Guard scenarios ──────────────────────────────────────────────────────────


def test_deadband_scenario_masks_every_tick() -> None:
    trace = run("deadband_mute")
    assert _mask_fraction(trace, MaskReason.DEADBAND) == 1.0
    # Offset must be exactly 0 (or decaying-EMA near-0) throughout.
    for r in trace:
        assert abs(r.result.offset) < 1e-3


def test_low_confidence_scenario_masks_every_tick() -> None:
    trace = run("low_confidence_mute")
    assert _mask_fraction(trace, MaskReason.LOW_CONFIDENCE) == 1.0
    for r in trace:
        assert r.result.offset == 0.0 or abs(r.result.offset) < 1e-3


def test_turn_command_masks_every_tick() -> None:
    trace = run("turn_command_mute")
    assert _mask_fraction(trace, MaskReason.HIGH_CMD) == 1.0
    # AI turn passes through unchanged (within slew-rate ramp-up).
    # After ~1s at slew=2, output should reach 0.4.
    assert trace[-1].result.angular_out > 0.35


def test_kill_switch_masks_every_tick() -> None:
    trace = run("kill_switch_mute")
    assert _mask_fraction(trace, MaskReason.DISABLED) == 1.0


def test_stale_after_servo_crash() -> None:
    # Servo publishes for 0.3s then goes quiet; correction_timeout=0.5s.
    trace = run("stale_correction", duration=2.0, freeze_servo_after=0.3)
    # First handful of ticks are fresh → NONE; after 0.3 + 0.5 = 0.8s → STALE
    stale_after = [r for r in trace if r.t > 0.9]
    assert all(r.result.mask_reason is MaskReason.STALE for r in stale_after)


# ── EMA / smoothing ──────────────────────────────────────────────────────────


def test_mask_then_recover_is_continuous() -> None:
    trace = run("mask_then_recover", duration=4.0)
    # Step-to-step delta must never exceed slew_rate * dt (no discontinuity at
    # re-enable moment).
    max_delta = CFG.slew_rate * CFG.dt + 1e-9
    for a, b in zip(trace, trace[1:]):
        assert abs(b.result.angular_out - a.result.angular_out) <= max_delta

    # While masked (t<2s) EMA must decay.
    masked_phase = [r for r in trace if r.t < 1.9]
    # At t~0: ema starts at 0, builds up from first unmasked tick? no — masked
    # the whole time. So ema stays tiny.
    assert abs(masked_phase[-1].result.ema_corr) < 1e-3

    # After recovery EMA must grow.
    recovered = [r for r in trace if r.t > 3.5]
    assert abs(recovered[-1].result.ema_corr) > 0.05


# ── Saturation ───────────────────────────────────────────────────────────────


def test_clip_saturation_hits_max_correction() -> None:
    trace = run("clip_saturation", duration=2.0)
    # After EMA warm-up, offset should saturate exactly at max_correction.
    tail = trace[-10:]
    for r in tail:
        assert r.result.offset == CFG.max_correction


def test_output_respects_slew_rate_from_cold_start() -> None:
    trace = run("clip_saturation", duration=2.0)
    # From previous_out=0, first step can move at most slew * dt.
    first = trace[0].result
    assert abs(first.angular_out) <= CFG.slew_rate * CFG.dt + 1e-9
