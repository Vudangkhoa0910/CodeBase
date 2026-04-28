"""Round-trip + layout contract tests for wire.py.

The wire layout is load-bearing: TUI + rqt_plot consumers decode by fixed
index. Keep these tests strict so accidental reordering breaks CI.
"""

from __future__ import annotations

import pytest

from lane_keep_assist.fusion import (
    HIGH_CMD_FWD,
    HIGH_CMD_RIGHT,
    FusionResult,
    MaskReason,
)
from lane_keep_assist.wire import (
    FIELDS,
    FIELD_INDEX,
    N_FIELDS,
    WIRE_VERSION,
    FusionSnapshot,
    encode,
)


def test_wire_version_is_1() -> None:
    # If you bump WIRE_VERSION, update every subscriber (lka_tui_node, plot
    # configs, rosbag analysers) and adjust this test intentionally.
    assert WIRE_VERSION == 1


def test_field_layout_is_frozen() -> None:
    # Indexes used by rqt_plot / TUI. Any change here is a breaking change.
    assert FIELDS == (
        "ai_angular", "ai_linear", "corr_raw", "ema_corr",
        "offset", "angular_out", "linear_out", "err_px",
        "confidence", "high_cmd", "mask_code", "enable",
    )
    assert N_FIELDS == 12
    assert FIELD_INDEX["mask_code"] == 10
    assert FIELD_INDEX["enable"] == 11


def test_snapshot_pack_unpack_roundtrip() -> None:
    snap = FusionSnapshot(
        ai_angular=0.123, ai_linear=0.45, corr_raw=-0.321, ema_corr=-0.04,
        offset=-0.009, angular_out=0.114, linear_out=0.45, err_px=-146.0,
        confidence=0.83, high_cmd=HIGH_CMD_FWD,
        mask_reason=MaskReason.NONE, enable=True,
    )
    data = snap.pack()
    assert len(data) == N_FIELDS
    round_trip = FusionSnapshot.unpack(data)
    assert round_trip == snap


def test_encode_from_fusion_result_matches_wire_layout() -> None:
    result = FusionResult(
        angular_out=0.10, linear_out=0.5, offset=-0.02, ema_corr=-0.03,
        mask_reason=MaskReason.DEADBAND, ai_angular=0.12, corr_raw=-0.5,
    )
    data = encode(result, high_cmd=HIGH_CMD_RIGHT, enable=False,
                  err_px=50.0, confidence=0.9)
    assert data[FIELD_INDEX["ai_angular"]] == pytest.approx(0.12)
    assert data[FIELD_INDEX["ai_linear"]] == pytest.approx(0.5)
    assert data[FIELD_INDEX["corr_raw"]] == pytest.approx(-0.5)
    assert data[FIELD_INDEX["offset"]] == pytest.approx(-0.02)
    assert data[FIELD_INDEX["angular_out"]] == pytest.approx(0.10)
    assert data[FIELD_INDEX["err_px"]] == pytest.approx(50.0)
    assert data[FIELD_INDEX["confidence"]] == pytest.approx(0.9)
    assert int(round(data[FIELD_INDEX["high_cmd"]])) == HIGH_CMD_RIGHT
    # DEADBAND is index 3 in the MaskReason enum (NONE=0, DISABLED=1, STALE=2, DEADBAND=3)
    assert int(round(data[FIELD_INDEX["mask_code"]])) == 3
    assert data[FIELD_INDEX["enable"]] == 0.0


def test_unpack_rejects_short_payload() -> None:
    with pytest.raises(ValueError):
        FusionSnapshot.unpack([0.0] * (N_FIELDS - 1))


def test_unpack_handles_unknown_mask_code_gracefully() -> None:
    # If a future publisher adds a new MaskReason we don't know about, fall
    # back to NONE rather than crashing the TUI.
    data = [0.0] * N_FIELDS
    data[10] = 99.0  # mask_code out of range
    snap = FusionSnapshot.unpack(data)
    assert snap.mask_reason is MaskReason.NONE
