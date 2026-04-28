"""Pure fusion logic for the correction-layer LKA.

This module contains NO ROS imports so the same code path can be exercised
by pytest, replayed against CSV logs, or driven from a fake publisher in
the ``sim/`` directory.

The ROS 2 node in ``scripts/lka_fusion_node.py`` is a thin shell around
:class:`FusionState`: callbacks write into the state, the timer calls
:meth:`FusionState.step`, and the returned tuple is published.

Guards (all must pass for a correction to be applied)
-----------------------------------------------------
1. ``enable_lka``              — master kill-switch
2. correction age < timeout    — drops stale servo messages
3. ``|corr_raw| < saturation`` — servo at its own ±max_dw clip has no info
                                  content (bang-bang); muting prevents a
                                  persistent noise-floor bias from leaking
                                  into the AI command
4. ``|err_px| >= deadband``    — AI already on target → no correction
5. ``confidence >= threshold`` — unreliable detection → ignore
6. high_cmd fresh              — stale /map_status → fail-closed (planner unknown)
7. ``high_cmd == FWD``         — planner owns lateral on turns
8. post-turn cooldown          — mute for ``post_turn_cooldown_s`` after exiting a turn

Shaping (always applied even when masked — EMA decays to 0)
-----------------------------------------------------------
* EMA alpha on raw correction (smooths spikes)
* gain ``k_corr``
* hard clip to ``±max_correction`` (rad/s)
* ramp-up after turn exit: linear 0→1 over ``reengage_ramp_s``
* slew-rate limit on the FUSED output (rad/s²)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional


# Internal high-level command enumeration used by the fusion guard + wire
# telemetry. The upstream planner (route_planner_v2) publishes MapStatus
# with a DIFFERENT convention (see cargobot_msgs/msg/MapStatus.msg):
#
#     MapStatus.high_cmd:  0 = straight, 1 = LEFT, -1 = RIGHT
#     LKA internal:        0 = FWD,      1 = RIGHT, 2 = LEFT
#
# Use :func:`normalize_high_cmd` at the ROS subscription boundary to map
# the signed planner value into the LKA internal enum so wire.py / TUI /
# mask code stays stable across renames upstream.
HIGH_CMD_FWD = 0
HIGH_CMD_RIGHT = 1
HIGH_CMD_LEFT = 2


def normalize_high_cmd(raw: int) -> int:
    """Map MapStatus.high_cmd (planner encoding) → LKA internal enum.

    Planner: ``0=straight``, ``1=LEFT``, ``-1=RIGHT``.
    LKA:     ``HIGH_CMD_FWD=0``, ``HIGH_CMD_RIGHT=1``, ``HIGH_CMD_LEFT=2``.

    Any non-zero value is treated as a turn (guard mutes correction). Positive
    values map to LEFT, negative to RIGHT, so downstream TUI labels read
    correctly even if the planner ever emits ``2`` (U-turn-left) etc.
    """
    r = int(raw)
    if r == 0:
        return HIGH_CMD_FWD
    if r < 0:
        return HIGH_CMD_RIGHT
    return HIGH_CMD_LEFT


class MaskReason(str, Enum):
    """Why a correction was zeroed in a given step, if any.

    Order is load-bearing: the integer index (see :data:`MASK_CODE`) is part
    of the ``/lka_fusion_state`` Float32MultiArray wire format that the TUI
    and rqt_plot subscribers decode. Do not reorder without bumping readers.
    """

    NONE = "none"
    DISABLED = "disabled"
    STALE = "stale"
    DEADBAND = "deadband"
    LOW_CONFIDENCE = "conf"
    HIGH_CMD = "high_cmd"
    NO_AI = "no_ai"
    # New reasons are APPENDED. Existing indices (0..6) are wire-format
    # contracts with TUI / rqt_plot consumers — see lane_keep_assist.wire.
    SATURATED = "saturated"


MASK_CODE: dict[MaskReason, int] = {r: i for i, r in enumerate(MaskReason)}
MASK_BY_CODE: dict[int, MaskReason] = {i: r for r, i in MASK_CODE.items()}


@dataclass(frozen=True)
class FusionConfig:
    """Tunable knobs. Defaults come from fusion demo v4 (2026-02-10)."""

    max_correction: float = 0.15        # rad/s hard clip
    k_corr: float = 0.18                # gain applied before clip
    correction_ema: float = 0.12        # EMA alpha (low = more smoothing)
    deadband_err_px: float = 80.0       # |err_px| below this → muted
    confidence_threshold: float = 0.6   # rows/TARGET_ROWS must exceed this
    correction_timeout: float = 0.5     # s — stale correction → muted
    slew_rate: float = 2.0              # rad/s² limit on final output
    publish_hz: float = 30.0            # loop rate

    # Saturation guard: servo publishes angular clipped to its own ±max_dw.
    # When |corr_raw| hits that clip the signal is a bang-bang rail with no
    # information about the true residual — forwarding it into the EMA adds
    # a persistent offset that fights the AI. Set this a hair below servo
    # max_dw (e.g. 0.38 when servo max_dw=0.40) to treat saturated ticks as
    # "no data". 0.0 disables the guard (pre-2026-04-24 behaviour).
    saturation_threshold: float = 0.0   # rad/s; 0 → disabled

    # Turn-handling (post-turn hysteresis) ────────────────────────────────
    # When the planner clears a turn (non-FWD → FWD), the AI still needs a
    # beat to recover the straight trajectory. Re-engaging correction
    # immediately has caused it to fight the recovery and over-steer.
    post_turn_cooldown_s: float = 1.5   # full mute window after turn exit
    reengage_ramp_s: float = 0.5        # linear 0→1 scale after cooldown

    # Fail-closed when /map_status goes silent (planner crashed / unplugged).
    # 0 → disabled (trust last known value forever). Production: ~1.0s.
    high_cmd_stale_timeout: float = 0.0

    def __post_init__(self) -> None:
        # Fail loudly if anyone tunes a value outside safe bounds.
        if self.max_correction < 0 or self.max_correction > 0.30:
            raise ValueError(
                f"max_correction must be in [0, 0.30] rad/s, got {self.max_correction}"
            )
        if not 0.0 < self.correction_ema <= 1.0:
            raise ValueError(f"correction_ema must be in (0, 1], got {self.correction_ema}")
        if self.publish_hz <= 0:
            raise ValueError("publish_hz must be > 0")
        if self.post_turn_cooldown_s < 0:
            raise ValueError("post_turn_cooldown_s must be >= 0")
        if self.reengage_ramp_s < 0:
            raise ValueError("reengage_ramp_s must be >= 0")
        if self.high_cmd_stale_timeout < 0:
            raise ValueError("high_cmd_stale_timeout must be >= 0")
        if self.saturation_threshold < 0:
            raise ValueError("saturation_threshold must be >= 0")

    @property
    def dt(self) -> float:
        return 1.0 / self.publish_hz


@dataclass
class _Counters:
    frames: int = 0
    corrections: int = 0
    masked: dict = field(default_factory=lambda: {r.value: 0 for r in MaskReason if r is not MaskReason.NONE})


@dataclass
class FusionResult:
    """Output of a single :meth:`FusionState.step` call."""

    angular_out: float
    linear_out: float
    offset: float          # effective correction that was added to AI (rad/s, post-clip)
    ema_corr: float        # filtered correction (rad/s, pre-clip)
    mask_reason: MaskReason
    ai_angular: float
    corr_raw: float        # last raw correction from servo (unfiltered, unmasked)


class FusionState:
    """Stateful correction-layer fusion engine.

    Typical ROS wiring:

    >>> state = FusionState(FusionConfig())
    >>> # from subscription callbacks:
    >>> state.set_ai(angular_ai, linear_ai, now)
    >>> state.set_correction(angular_raw, now)
    >>> state.set_servo_status(err_px=120.0, confidence=0.82)
    >>> state.set_high_cmd(HIGH_CMD_FWD)
    >>> state.set_enable(True)
    >>> # from the publish timer:
    >>> result = state.step(now)
    >>> publish(result.angular_out, result.linear_out)
    """

    def __init__(self, cfg: FusionConfig, *, enable_lka: bool = True) -> None:
        self.cfg = cfg
        self._enable_lka = enable_lka

        # Raw latest inputs
        self._ai_angular: Optional[float] = None
        self._ai_linear: float = 0.0
        self._ai_stamp: float = 0.0

        self._corr_raw: float = 0.0
        self._corr_stamp: float = 0.0

        self._err_px: float = 0.0
        self._confidence: float = 0.0

        self._high_cmd: int = HIGH_CMD_FWD
        # 0.0 means "never received a /map_status msg" — stale check stays
        # disarmed until the first observation so unit tests that never set
        # it keep working. Production node always passes ``now``.
        self._high_cmd_stamp: float = 0.0
        # Timestamp of the last non-FWD → FWD transition, for cooldown/ramp.
        # 0.0 means "never exited a turn" → cooldown/ramp inactive.
        self._last_turn_exit_stamp: float = 0.0

        # Filter / slew state
        self._ema_corr: float = 0.0
        self._prev_out: float = 0.0

        self.counters = _Counters()

    # ── Setters (called from ROS subscribers or sim publishers) ───────────

    def set_ai(self, angular: float, linear: float, now: float) -> None:
        self._ai_angular = float(angular)
        self._ai_linear = float(linear)
        self._ai_stamp = float(now)

    def set_correction(self, angular_raw: float, now: float) -> None:
        self._corr_raw = float(angular_raw)
        self._corr_stamp = float(now)

    def set_servo_status(self, err_px: float, confidence: float) -> None:
        self._err_px = float(err_px)
        self._confidence = max(0.0, min(1.0, float(confidence)))

    def set_high_cmd(self, high_cmd: int, now: Optional[float] = None) -> None:
        """Update the latest planner command.

        ``now`` is required in production so the stale-watchdog + post-turn
        cooldown have a timebase. It is optional for unit tests that don't
        care about those features (stale check stays disarmed while
        ``_high_cmd_stamp == 0.0``).
        """
        new_cmd = int(high_cmd)
        if now is not None:
            now_f = float(now)
            # Arm the post-turn cooldown on transitions out of a turn.
            if self._high_cmd != HIGH_CMD_FWD and new_cmd == HIGH_CMD_FWD:
                self._last_turn_exit_stamp = now_f
            self._high_cmd_stamp = now_f
        self._high_cmd = new_cmd

    def set_enable(self, enabled: bool) -> None:
        self._enable_lka = bool(enabled)

    # ── Read-only introspection (debug / tests) ───────────────────────────

    @property
    def enabled(self) -> bool:
        return self._enable_lka

    @property
    def ema_corr(self) -> float:
        return self._ema_corr

    # ── Main step ─────────────────────────────────────────────────────────

    def step(self, now: float) -> Optional[FusionResult]:
        """Compute one fused output. Returns None if no AI command yet."""
        self.counters.frames += 1
        cfg = self.cfg

        if self._ai_angular is None:
            # No AI → don't publish. Upstream motion control stays idle.
            return None

        # ── Decide guard outcome (first-match) ─────────────────────────────
        correction, mask = self._apply_guards(now)
        if mask is not MaskReason.NONE:
            self.counters.masked[mask.value] += 1

        # ── EMA ALWAYS runs so masked periods decay smoothly to 0 ─────────
        self._ema_corr = cfg.correction_ema * correction + (1.0 - cfg.correction_ema) * self._ema_corr

        # ── Gain + hard clip ──────────────────────────────────────────────
        offset = cfg.k_corr * self._ema_corr
        offset = _clip(offset, -cfg.max_correction, cfg.max_correction)

        # ── Fuse + slew-rate on final output ──────────────────────────────
        target = self._ai_angular + offset
        max_delta = cfg.slew_rate * cfg.dt
        delta = _clip(target - self._prev_out, -max_delta, max_delta)
        angular_out = self._prev_out + delta
        self._prev_out = angular_out

        if abs(offset) > 1e-4:
            self.counters.corrections += 1

        return FusionResult(
            angular_out=angular_out,
            linear_out=self._ai_linear,
            offset=offset,
            ema_corr=self._ema_corr,
            mask_reason=mask,
            ai_angular=self._ai_angular,
            corr_raw=self._corr_raw,
        )

    # ── Internal ──────────────────────────────────────────────────────────

    def _apply_guards(self, now: float) -> tuple[float, MaskReason]:
        """First-match guard cascade. Returns (effective_correction, mask_reason)."""
        cfg = self.cfg
        if not self._enable_lka:
            return 0.0, MaskReason.DISABLED
        if (now - self._corr_stamp) > cfg.correction_timeout:
            return 0.0, MaskReason.STALE
        # Servo-saturation guard. Must come BEFORE deadband/confidence so
        # a bang-bang rail is muted even when err_px is above deadband
        # (the common failure mode: overlay miscalibration pins err high,
        # servo saturates at ±max_dw, fusion blindly injects a constant
        # offset into AI).
        if (cfg.saturation_threshold > 0.0
                and abs(self._corr_raw) >= cfg.saturation_threshold):
            return 0.0, MaskReason.SATURATED
        if abs(self._err_px) < cfg.deadband_err_px:
            return 0.0, MaskReason.DEADBAND
        if self._confidence < cfg.confidence_threshold:
            return 0.0, MaskReason.LOW_CONFIDENCE
        # Stale /map_status → fail-closed. Arm only after the first msg so
        # unit tests that never set high_cmd keep passing.
        if (cfg.high_cmd_stale_timeout > 0.0
                and self._high_cmd_stamp > 0.0
                and (now - self._high_cmd_stamp) > cfg.high_cmd_stale_timeout):
            return 0.0, MaskReason.HIGH_CMD
        if self._high_cmd != HIGH_CMD_FWD:
            return 0.0, MaskReason.HIGH_CMD
        # Post-turn cooldown: stay muted for a beat after the planner
        # clears the turn so the AI can recover the straight line
        # unassisted before correction re-engages.
        if self._last_turn_exit_stamp > 0.0:
            time_since_exit = now - self._last_turn_exit_stamp
            if time_since_exit < cfg.post_turn_cooldown_s:
                return 0.0, MaskReason.HIGH_CMD
            # Ramp-up: linear 0→1 over reengage_ramp_s after cooldown ends.
            if cfg.reengage_ramp_s > 0.0:
                ramp_t = time_since_exit - cfg.post_turn_cooldown_s
                if ramp_t < cfg.reengage_ramp_s:
                    scale = max(0.0, min(1.0, ramp_t / cfg.reengage_ramp_s))
                    return self._corr_raw * scale, MaskReason.NONE
        return self._corr_raw, MaskReason.NONE


def _clip(x: float, lo: float, hi: float) -> float:
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x
