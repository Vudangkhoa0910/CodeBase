"""Unit tests for the /lateral_servo_status string parser."""

from __future__ import annotations

import pytest

from lane_keep_assist.servo_status import (
    DEFAULT_TARGET_ROWS,
    ServoStatus,
    parse_servo_status,
)


# ── Happy path ───────────────────────────────────────────────────────────────


def test_parse_full_string() -> None:
    text = "err_px=+164 err_norm=+0.341 dw=+0.273 v=0.5 rows=109 det=93%"
    result = parse_servo_status(text)
    assert result is not None
    assert result.err_px == pytest.approx(164.0)
    assert result.confidence == pytest.approx(1.0)  # 109 / 109


def test_parse_negative_err_px() -> None:
    result = parse_servo_status("err_px=-80 rows=90")
    assert result is not None
    assert result.err_px == pytest.approx(-80.0)
    assert result.confidence == pytest.approx(90.0 / DEFAULT_TARGET_ROWS)


def test_parse_float_values() -> None:
    result = parse_servo_status("err_px=164.5 rows=100.0")
    assert result is not None
    assert result.err_px == pytest.approx(164.5)
    assert result.confidence == pytest.approx(100.0 / DEFAULT_TARGET_ROWS)


# ── Confidence clipping ──────────────────────────────────────────────────────


def test_confidence_clips_above_one() -> None:
    # More rows than target should still clip to 1.0 (no overshoot).
    result = parse_servo_status("err_px=0 rows=500")
    assert result is not None
    assert result.confidence == pytest.approx(1.0)


def test_confidence_is_zero_when_rows_zero() -> None:
    result = parse_servo_status("err_px=0 rows=0")
    assert result is not None
    assert result.confidence == pytest.approx(0.0)


def test_confidence_clips_below_zero() -> None:
    # Negative rows shouldn't happen in practice but parser must be defensive.
    result = parse_servo_status("err_px=0 rows=-5")
    assert result is not None
    assert result.confidence == pytest.approx(0.0)


def test_custom_target_rows() -> None:
    result = parse_servo_status("err_px=0 rows=50", target_rows=100)
    assert result is not None
    assert result.confidence == pytest.approx(0.5)


def test_zero_target_rows_is_safe() -> None:
    # Division-by-zero guard: invalid target collapses confidence to 0.0.
    result = parse_servo_status("err_px=0 rows=50", target_rows=0)
    assert result is not None
    assert result.confidence == pytest.approx(0.0)


def test_inline_target_overrides_kwarg() -> None:
    # Servo publishes a resolution-aware ``target=``; it must win over the
    # legacy default so Bulldog04 (360p, target=112) doesn't normalise
    # against the 720p-pinned 109.
    result = parse_servo_status(
        "err_px=0 rows=56 target=112 det=50%",
        target_rows=109,
    )
    assert result is not None
    assert result.confidence == pytest.approx(56.0 / 112.0)


def test_invalid_inline_target_falls_back() -> None:
    result = parse_servo_status(
        "err_px=0 rows=50 target=bad",
        target_rows=100,
    )
    assert result is not None
    assert result.confidence == pytest.approx(0.5)


def test_nonpositive_inline_target_falls_back() -> None:
    result = parse_servo_status(
        "err_px=0 rows=50 target=0",
        target_rows=100,
    )
    assert result is not None
    assert result.confidence == pytest.approx(0.5)


# ── Rejected / partial inputs ────────────────────────────────────────────────


def test_empty_string_returns_none() -> None:
    assert parse_servo_status("") is None


def test_missing_err_px_returns_none() -> None:
    # Safer to hold last valid status than to mix stale/fresh fields.
    assert parse_servo_status("rows=100 det=80%") is None


def test_missing_rows_returns_none() -> None:
    assert parse_servo_status("err_px=100 det=80%") is None


def test_garbage_values_return_none() -> None:
    assert parse_servo_status("err_px=abc rows=100") is None
    assert parse_servo_status("err_px=100 rows=xyz") is None


def test_unrelated_tokens_are_ignored() -> None:
    # Extra fields shouldn't break parsing so we can evolve the producer
    # without coordinating a parser change.
    result = parse_servo_status("something=else err_px=20 unused=1.5 rows=60 trailing=foo")
    assert result is not None
    assert result.err_px == pytest.approx(20.0)


def test_tokens_without_equals_are_skipped() -> None:
    result = parse_servo_status("junk err_px=10 more_junk rows=55")
    assert result is not None
    assert result.err_px == pytest.approx(10.0)


# ── Return type ──────────────────────────────────────────────────────────────


def test_returns_servo_status_instance() -> None:
    result = parse_servo_status("err_px=0 rows=109")
    assert isinstance(result, ServoStatus)
