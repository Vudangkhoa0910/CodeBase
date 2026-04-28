"""Wire format for ``/lka_fusion_state`` (Float32MultiArray).

Structured debug snapshot published by ``lka_fusion_node`` at the fusion
loop rate (publish_hz, default 30 Hz). Consumed by:

* ``rqt_plot /lka_fusion_state/data[N]`` — live-plot any scalar by index.
* ``lka_tui_node`` — full-screen live dashboard.
* Any third-party recorder (Foxglove, plotjuggler, rosbag).

The layout is a fixed-length ``list[float]`` so subscribers don't need a
custom message definition. Adding a field is a breaking change — bump
:data:`WIRE_VERSION` and keep the existing indices stable so old logs and
plot configs still work.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Sequence

from lane_keep_assist.fusion import MASK_BY_CODE, MASK_CODE, FusionResult, MaskReason


WIRE_VERSION: int = 1

# Field order = Float32MultiArray index. DO NOT reorder without bumping
# WIRE_VERSION and notifying every consumer (at least lka_tui_node).
FIELDS: tuple[str, ...] = (
    "ai_angular",     # 0  AI (SUMTN) raw angular command, rad/s
    "ai_linear",      # 1  AI linear command, m/s
    "corr_raw",       # 2  latest raw correction from servo, rad/s
    "ema_corr",       # 3  EMA-smoothed correction (pre-gain, pre-clip), rad/s
    "offset",         # 4  final clipped correction added to AI, rad/s
    "angular_out",    # 5  fused angular after slew-rate limit, rad/s
    "linear_out",     # 6  fused linear (= ai_linear), m/s
    "err_px",         # 7  lateral error from servo status, px
    "confidence",     # 8  detection confidence [0..1]
    "high_cmd",       # 9  current high-level cmd (0=FWD, 1=RIGHT, 2=LEFT)
    "mask_code",      # 10 MaskReason index (see lane_keep_assist.fusion.MASK_CODE)
    "enable",         # 11 1.0 if enable_lka else 0.0
)
FIELD_INDEX: dict[str, int] = {name: i for i, name in enumerate(FIELDS)}
N_FIELDS: int = len(FIELDS)


@dataclass(frozen=True)
class FusionSnapshot:
    """Typed view of one wire payload. Decoded from the flat float array."""

    ai_angular: float
    ai_linear: float
    corr_raw: float
    ema_corr: float
    offset: float
    angular_out: float
    linear_out: float
    err_px: float
    confidence: float
    high_cmd: int
    mask_reason: MaskReason
    enable: bool

    def pack(self) -> List[float]:
        return [
            self.ai_angular, self.ai_linear, self.corr_raw, self.ema_corr,
            self.offset, self.angular_out, self.linear_out, self.err_px,
            self.confidence, float(self.high_cmd),
            float(MASK_CODE[self.mask_reason]), 1.0 if self.enable else 0.0,
        ]

    @classmethod
    def unpack(cls, data: Sequence[float]) -> "FusionSnapshot":
        if len(data) < N_FIELDS:
            raise ValueError(
                f"wire payload too short: got {len(data)}, expected {N_FIELDS}"
            )
        mask_idx = int(round(data[10]))
        return cls(
            ai_angular=float(data[0]),
            ai_linear=float(data[1]),
            corr_raw=float(data[2]),
            ema_corr=float(data[3]),
            offset=float(data[4]),
            angular_out=float(data[5]),
            linear_out=float(data[6]),
            err_px=float(data[7]),
            confidence=float(data[8]),
            high_cmd=int(round(data[9])),
            mask_reason=MASK_BY_CODE.get(mask_idx, MaskReason.NONE),
            enable=bool(round(data[11])),
        )


def encode(result: FusionResult, *, high_cmd: int, enable: bool,
           err_px: float, confidence: float) -> List[float]:
    """Build a Float32MultiArray.data payload from a FusionResult + side signals.

    ``FusionResult`` alone doesn't carry err_px/confidence/high_cmd/enable, so
    the fusion node passes those in explicitly.
    """
    return [
        result.ai_angular, result.linear_out, result.corr_raw, result.ema_corr,
        result.offset, result.angular_out, result.linear_out, err_px,
        confidence, float(high_cmd), float(MASK_CODE[result.mask_reason]),
        1.0 if enable else 0.0,
    ]
