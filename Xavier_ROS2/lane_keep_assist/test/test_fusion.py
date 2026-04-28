"""Guard-by-guard unit tests for the fusion engine (no ROS required)."""

from __future__ import annotations

import pytest

from lane_keep_assist.fusion import (
    HIGH_CMD_FWD,
    HIGH_CMD_LEFT,
    HIGH_CMD_RIGHT,
    FusionConfig,
    FusionState,
    MaskReason,
    normalize_high_cmd,
)


# ── Config helpers ────────────────────────────────────────────────────────────


def make_state(**overrides) -> FusionState:
    """Build a state with mostly-default config but no slew/EMA smoothing so
    the algebra in individual-guard tests stays tractable. Tests that care
    about smoothing or slew override those explicitly."""
    defaults = dict(
        max_correction=0.15,
        k_corr=1.0,          # unit gain → easier arithmetic
        correction_ema=1.0,  # no smoothing by default
        deadband_err_px=80.0,
        confidence_threshold=0.6,
        correction_timeout=0.5,
        slew_rate=1000.0,    # effectively no slew limit
        publish_hz=30.0,
    )
    defaults.update(overrides)
    return FusionState(FusionConfig(**defaults))


def prime(state: FusionState, *, ai_angular=0.1, corr=0.5, err_px=200.0,
          confidence=0.9, high_cmd=HIGH_CMD_FWD, now=1.0) -> None:
    """Preload every input so that all guards pass on the happy path."""
    state.set_ai(angular=ai_angular, linear=0.5, now=now)
    state.set_correction(angular_raw=corr, now=now)
    state.set_servo_status(err_px=err_px, confidence=confidence)
    state.set_high_cmd(high_cmd)
    state.set_enable(True)


# ── Happy path ────────────────────────────────────────────────────────────────


def test_no_ai_returns_none() -> None:
    state = make_state()
    state.set_correction(0.5, now=1.0)
    assert state.step(now=1.0) is None


def test_happy_path_applies_correction() -> None:
    # Loosest legal clip (0.30) so we see the full arithmetic, not the clamp.
    state = make_state(max_correction=0.30)
    prime(state, ai_angular=0.1, corr=0.25)
    res = state.step(now=1.0)
    assert res is not None
    assert res.mask_reason is MaskReason.NONE
    # unit gain, alpha=1.0, no slew → output = ai + corr
    assert res.offset == pytest.approx(0.25)
    assert res.angular_out == pytest.approx(0.35)


def test_max_correction_clips_positive_and_negative() -> None:
    state = make_state(max_correction=0.15)
    prime(state, ai_angular=0.0, corr=2.0)
    assert state.step(now=1.0).offset == pytest.approx(0.15)

    state = make_state(max_correction=0.15)
    prime(state, ai_angular=0.0, corr=-2.0)
    assert state.step(now=1.0).offset == pytest.approx(-0.15)


# ── Guard 1: kill-switch ─────────────────────────────────────────────────────


def test_disabled_masks_correction() -> None:
    state = make_state()
    prime(state)
    state.set_enable(False)
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.DISABLED
    assert res.offset == 0.0


# ── Guard 2: staleness ───────────────────────────────────────────────────────


def test_stale_correction_masked() -> None:
    state = make_state(correction_timeout=0.5)
    prime(state, now=1.0)
    # advance the clock past the timeout without new correction msgs
    res = state.step(now=2.0)
    assert res.mask_reason is MaskReason.STALE


def test_fresh_correction_passes() -> None:
    state = make_state(correction_timeout=0.5)
    prime(state, now=1.0)
    res = state.step(now=1.3)  # still fresh
    assert res.mask_reason is MaskReason.NONE


# ── Guard 3: deadband ────────────────────────────────────────────────────────


def test_err_inside_deadband_masks() -> None:
    state = make_state(deadband_err_px=80.0)
    prime(state, err_px=50.0)
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.DEADBAND


def test_err_outside_deadband_passes() -> None:
    state = make_state(deadband_err_px=80.0)
    prime(state, err_px=81.0)
    assert state.step(now=1.0).mask_reason is MaskReason.NONE
    prime(state, err_px=-90.0)
    assert state.step(now=1.0).mask_reason is MaskReason.NONE


# ── Guard 4: confidence ──────────────────────────────────────────────────────


def test_low_confidence_masks() -> None:
    state = make_state(confidence_threshold=0.6)
    prime(state, confidence=0.3)
    assert state.step(now=1.0).mask_reason is MaskReason.LOW_CONFIDENCE


def test_high_confidence_passes() -> None:
    state = make_state(confidence_threshold=0.6)
    prime(state, confidence=0.8)
    assert state.step(now=1.0).mask_reason is MaskReason.NONE


# ── Guard 5: high_cmd turn mask ──────────────────────────────────────────────


@pytest.mark.parametrize("hc", [HIGH_CMD_LEFT, HIGH_CMD_RIGHT])
def test_turn_command_masks(hc: int) -> None:
    state = make_state()
    prime(state, high_cmd=hc)
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.HIGH_CMD


def test_forward_command_passes() -> None:
    state = make_state()
    prime(state, high_cmd=HIGH_CMD_FWD)
    assert state.step(now=1.0).mask_reason is MaskReason.NONE


# ── EMA smoothing decays correction toward zero during mask ──────────────────


def test_ema_decays_during_mask() -> None:
    state = make_state(correction_ema=0.5, max_correction=0.30)
    # Build up EMA with an unmasked step.
    prime(state, corr=0.4, now=1.0)
    r1 = state.step(now=1.0)
    assert r1.ema_corr == pytest.approx(0.2)  # 0.5 * 0.4 + 0.5 * 0

    # Mask via kill-switch and ensure EMA decays.
    state.set_enable(False)
    # keep correction fresh so only DISABLED guard fires
    state.set_correction(angular_raw=0.4, now=1.1)
    r2 = state.step(now=1.1)
    assert r2.mask_reason is MaskReason.DISABLED
    assert r2.ema_corr == pytest.approx(0.1)  # 0.5 * 0 + 0.5 * 0.2
    # gain=1 * 0.1 = 0.1, inside ±0.30 clip
    assert r2.offset == pytest.approx(0.1)


# ── Slew-rate limit ──────────────────────────────────────────────────────────


def test_slew_rate_limits_step_change() -> None:
    # Max delta per step = slew * dt = 1.0 * (1/30) ≈ 0.0333
    state = make_state(slew_rate=1.0, publish_hz=30.0, max_correction=0.30)
    # Large AI + correction → target well above 0, but first step can
    # move at most dt * slew from previous_out=0.
    prime(state, ai_angular=0.5, corr=0.25)
    r = state.step(now=1.0)
    assert r.angular_out == pytest.approx(1.0 / 30.0, abs=1e-6)


def test_slew_rate_allows_convergence() -> None:
    state = make_state(slew_rate=10.0, publish_hz=30.0, max_correction=0.30)
    prime(state, ai_angular=0.2, corr=0.0)
    # Over many steps, output should reach the target.
    for i in range(60):
        state.set_ai(0.2, 0.5, now=1.0 + i * (1 / 30))
        state.set_correction(0.0, now=1.0 + i * (1 / 30))
        r = state.step(now=1.0 + i * (1 / 30))
    assert r.angular_out == pytest.approx(0.2, abs=1e-4)


# ── Config validation ───────────────────────────────────────────────────────


def test_config_rejects_unsafe_max_correction() -> None:
    with pytest.raises(ValueError):
        FusionConfig(max_correction=0.5)  # above 0.30 guard


def test_config_rejects_bad_ema() -> None:
    with pytest.raises(ValueError):
        FusionConfig(correction_ema=0.0)
    with pytest.raises(ValueError):
        FusionConfig(correction_ema=1.5)


def test_config_rejects_negative_max_correction() -> None:
    with pytest.raises(ValueError):
        FusionConfig(max_correction=-0.1)


def test_config_rejects_bad_publish_hz() -> None:
    with pytest.raises(ValueError):
        FusionConfig(publish_hz=0.0)


# ── Counters ─────────────────────────────────────────────────────────────────


def test_counters_track_masks_and_corrections() -> None:
    state = make_state(correction_ema=1.0, max_correction=0.30)

    # 1 happy-path correction
    prime(state, corr=0.25, now=1.0)
    state.step(now=1.0)

    # 1 deadband mask
    prime(state, err_px=10.0, now=1.1)
    state.step(now=1.1)

    # 1 disabled mask
    prime(state, now=1.2)
    state.set_enable(False)
    state.step(now=1.2)

    assert state.counters.frames == 3
    assert state.counters.corrections == 1
    assert state.counters.masked["deadband"] == 1
    assert state.counters.masked["disabled"] == 1


# ── normalize_high_cmd: planner encoding → LKA enum ──────────────────────────


def test_normalize_high_cmd_zero_is_fwd() -> None:
    assert normalize_high_cmd(0) == HIGH_CMD_FWD


def test_normalize_high_cmd_positive_is_left() -> None:
    # MapStatus publishes 1 for LEFT turns.
    assert normalize_high_cmd(1) == HIGH_CMD_LEFT
    assert normalize_high_cmd(2) == HIGH_CMD_LEFT  # future U-turn-left etc.


def test_normalize_high_cmd_negative_is_right() -> None:
    # MapStatus publishes -1 for RIGHT turns.
    assert normalize_high_cmd(-1) == HIGH_CMD_RIGHT
    assert normalize_high_cmd(-2) == HIGH_CMD_RIGHT


# ── Guard 5b: /map_status stale-watchdog (fail-closed) ───────────────────────


def test_high_cmd_stale_fails_closed() -> None:
    state = FusionState(FusionConfig(
        max_correction=0.15, correction_ema=1.0, slew_rate=1000.0,
        correction_timeout=10.0, high_cmd_stale_timeout=1.0,
    ))
    state.set_ai(angular=0.0, linear=0.5, now=1.0)
    state.set_servo_status(err_px=200.0, confidence=0.9)
    state.set_enable(True)
    state.set_high_cmd(HIGH_CMD_FWD, now=1.0)
    # 2 s since last /map_status → watchdog bites.
    state.set_correction(angular_raw=0.5, now=3.0)
    res = state.step(now=3.0)
    assert res.mask_reason is MaskReason.HIGH_CMD


def test_high_cmd_stale_disarmed_by_default() -> None:
    # Default stale_timeout=0.0 → disabled regardless of age.
    state = make_state()
    prime(state, now=1.0)
    state.set_high_cmd(HIGH_CMD_FWD, now=1.0)
    state.set_correction(angular_raw=0.5, now=100.0)
    res = state.step(now=100.0)
    assert res.mask_reason is MaskReason.NONE


def test_high_cmd_stale_disarmed_before_first_msg() -> None:
    # Even with stale_timeout set, no /map_status yet → do not fail-closed.
    state = FusionState(FusionConfig(
        max_correction=0.15, correction_ema=1.0, slew_rate=1000.0,
        correction_timeout=1000.0, high_cmd_stale_timeout=1.0,
    ))
    state.set_ai(angular=0.0, linear=0.5, now=1.0)
    state.set_correction(angular_raw=0.5, now=1.0)
    state.set_servo_status(err_px=200.0, confidence=0.9)
    state.set_enable(True)
    # Intentionally skip set_high_cmd → _high_cmd_stamp stays 0.0.
    res = state.step(now=100.0)
    assert res.mask_reason is MaskReason.NONE


# ── Post-turn cooldown + re-engage ramp ──────────────────────────────────────


def _turn_exit_state(cooldown: float, ramp: float) -> FusionState:
    """Build a state that has just transitioned LEFT → FWD at t=1.0."""
    state = FusionState(FusionConfig(
        max_correction=0.30, k_corr=1.0, correction_ema=1.0,
        deadband_err_px=80.0, confidence_threshold=0.6,
        correction_timeout=10.0, slew_rate=1000.0, publish_hz=30.0,
        post_turn_cooldown_s=cooldown, reengage_ramp_s=ramp,
    ))
    state.set_ai(angular=0.0, linear=0.5, now=0.5)
    state.set_servo_status(err_px=200.0, confidence=0.9)
    state.set_enable(True)
    # Was in a turn.
    state.set_high_cmd(HIGH_CMD_LEFT, now=0.5)
    # Planner clears turn at t=1.0 → arms _last_turn_exit_stamp.
    state.set_high_cmd(HIGH_CMD_FWD, now=1.0)
    return state


def test_post_turn_cooldown_mutes_correction() -> None:
    state = _turn_exit_state(cooldown=1.5, ramp=0.5)
    state.set_correction(angular_raw=0.5, now=1.2)
    # t=1.2 is 0.2s after turn exit → inside full-mute cooldown.
    res = state.step(now=1.2)
    assert res.mask_reason is MaskReason.HIGH_CMD
    assert res.offset == 0.0


def test_reengage_ramp_scales_linearly() -> None:
    state = _turn_exit_state(cooldown=1.0, ramp=0.5)
    # Halfway through ramp → scale = 0.5.
    # cooldown ends at t=2.0; ramp ends at t=2.5; midpoint t=2.25.
    state.set_ai(angular=0.0, linear=0.5, now=2.25)
    state.set_correction(angular_raw=0.4, now=2.25)
    res = state.step(now=2.25)
    assert res.mask_reason is MaskReason.NONE
    # k_corr=1.0, ema=1.0 → offset ≈ corr_raw * scale = 0.4 * 0.5 = 0.2
    assert res.offset == pytest.approx(0.2, abs=1e-3)


def test_reengage_ramp_completes_at_full_scale() -> None:
    state = _turn_exit_state(cooldown=1.0, ramp=0.5)
    state.set_ai(angular=0.0, linear=0.5, now=2.6)
    state.set_correction(angular_raw=0.25, now=2.6)
    # t=2.6 > cooldown(1.0)+ramp(0.5) = 1.5 → full correction restored.
    res = state.step(now=2.6)
    assert res.mask_reason is MaskReason.NONE
    assert res.offset == pytest.approx(0.25, abs=1e-3)


def test_no_cooldown_if_no_turn_exit() -> None:
    # Never entered a turn → cooldown stays disarmed.
    state = make_state(post_turn_cooldown_s=1.5, reengage_ramp_s=0.5,
                       max_correction=0.30)
    prime(state, corr=0.2, high_cmd=HIGH_CMD_FWD, now=1.0)
    state.set_high_cmd(HIGH_CMD_FWD, now=1.0)
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.NONE
    assert res.offset == pytest.approx(0.2)


def test_straight_to_straight_does_not_arm_cooldown() -> None:
    # FWD → FWD is not a turn exit; cooldown must not arm spuriously.
    state = make_state(post_turn_cooldown_s=1.5, reengage_ramp_s=0.5,
                       max_correction=0.30)
    state.set_ai(angular=0.0, linear=0.5, now=1.0)
    state.set_correction(angular_raw=0.2, now=1.0)
    state.set_servo_status(err_px=200.0, confidence=0.9)
    state.set_enable(True)
    state.set_high_cmd(HIGH_CMD_FWD, now=0.5)
    state.set_high_cmd(HIGH_CMD_FWD, now=1.0)
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.NONE


# ── Guard: servo-saturation mute ─────────────────────────────────────────────


def test_saturation_guard_disabled_by_default() -> None:
    # saturation_threshold=0.0 → old behaviour, saturated corr still applied.
    state = make_state(max_correction=0.30)
    prime(state, corr=0.4)  # bang-bang rail
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.NONE
    assert res.offset == pytest.approx(0.30)  # clipped to max_correction


def test_saturation_guard_mutes_at_threshold() -> None:
    state = make_state(max_correction=0.30, saturation_threshold=0.38)
    prime(state, corr=0.40)  # servo pinned at its own max_dw=0.40
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.SATURATED
    assert res.offset == 0.0


def test_saturation_guard_passes_below_threshold() -> None:
    state = make_state(max_correction=0.30, saturation_threshold=0.38)
    prime(state, corr=0.30)  # linear range, below threshold
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.NONE
    assert res.offset == pytest.approx(0.30)


def test_saturation_guard_covers_negative_rail() -> None:
    state = make_state(max_correction=0.30, saturation_threshold=0.38)
    prime(state, corr=-0.40)
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.SATURATED


def test_saturation_guard_beats_deadband() -> None:
    # A saturated bang-bang must be muted even when err is well above deadband
    # (the exact failure mode we saw on the 2026-04-23 bag).
    state = make_state(max_correction=0.30, saturation_threshold=0.38,
                       deadband_err_px=80.0)
    prime(state, corr=0.40, err_px=200.0)
    res = state.step(now=1.0)
    assert res.mask_reason is MaskReason.SATURATED


def test_config_rejects_negative_saturation_threshold() -> None:
    with pytest.raises(ValueError):
        FusionConfig(saturation_threshold=-0.1)
