"""Parser for the ``/lateral_servo_status`` string topic.

Format emitted by ``lateral_servo_node`` looks like::

    err_px=+164 err_norm=+0.341 dw=+0.273 v=0.5 rows=109 target=112 det=93%

We only need ``err_px`` (for the deadband guard) and ``rows`` (used as a
proxy for detection confidence, normalised to [0, 1] by dividing by the
resolution-aware ``target`` count published by the servo itself).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

# Fallback only — used when the status line predates the ``target=`` field.
# Servo now publishes a resolution-aware value; callers may also override.
DEFAULT_TARGET_ROWS = 109


@dataclass
class ServoStatus:
    err_px: float
    confidence: float   # [0, 1]


def parse_servo_status(text: str, *, target_rows: int = DEFAULT_TARGET_ROWS) -> Optional[ServoStatus]:
    """Parse a lateral_servo_status line.

    Returns ``None`` if the string can't be parsed or lacks both fields.
    Partial strings (only err_px OR only rows) are rejected — it's safer
    to hold the last valid status than to mix fresh/stale values.

    The servo publishes a ``target=<N>`` field computed from the live
    camera+overlay resolution; when present, it overrides ``target_rows``.
    """
    if not text:
        return None
    tokens = [tok for tok in text.split() if "=" in tok]
    parts = {}
    for tok in tokens:
        k, _, v = tok.partition("=")
        parts[k.strip()] = v.strip()

    try:
        err_px_str = parts.get("err_px")
        rows_str = parts.get("rows")
        if err_px_str is None or rows_str is None:
            return None
        err_px = float(err_px_str)
        rows = float(rows_str)
    except ValueError:
        return None

    effective_target = target_rows
    tgt_str = parts.get("target")
    if tgt_str is not None:
        try:
            tgt = int(float(tgt_str))
            if tgt > 0:
                effective_target = tgt
        except ValueError:
            pass

    if effective_target <= 0:
        confidence = 0.0
    else:
        confidence = max(0.0, min(1.0, rows / float(effective_target)))
    return ServoStatus(err_px=err_px, confidence=confidence)
