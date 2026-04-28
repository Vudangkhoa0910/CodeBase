#!/usr/bin/env python3
"""Drive FusionState directly from a Scenario generator — no ROS required.

Used in two ways:

1. As a CLI:  ``python3 -m lane_keep_assist.offline_runner --scenario straight_right_edge_drift``
   Prints a compact summary and writes a CSV trace.

2. As a library: ``run(name, cfg)`` returns a list of (tick, FusionResult) pairs
   so pytest can assert on the trajectory shape (see ``test/test_scenarios.py``).

The runner is deliberately a pure translation of the scenario stream into
FusionState setter calls — no filtering, no smarts. If you want to change
how a guard behaves, touch ``lane_keep_assist/fusion.py`` and not the runner.
"""

from __future__ import annotations

import argparse
import csv
import os
from dataclasses import dataclass
from typing import Iterable, List

from lane_keep_assist.fusion import (
    FusionConfig,
    FusionResult,
    FusionState,
)
from lane_keep_assist.scenarios import SCENARIOS, ScenarioTick


@dataclass
class TraceRow:
    t: float
    tick: ScenarioTick
    result: FusionResult


def run(scenario_name: str, cfg: FusionConfig | None = None,
        duration: float = 3.0, hz: float = 30.0,
        freeze_servo_after: float | None = None) -> List[TraceRow]:
    """Execute a scenario end-to-end. Returns per-tick trace rows.

    ``freeze_servo_after``: stop feeding corr_raw to mimic servo crash. Used
    by the ``stale_correction`` scenario.
    """
    if scenario_name not in SCENARIOS:
        raise KeyError(f"Unknown scenario {scenario_name!r}. "
                       f"Available: {sorted(SCENARIOS)}")
    scenario = SCENARIOS[scenario_name]
    cfg = cfg or FusionConfig()
    state = FusionState(cfg)

    trace: List[TraceRow] = []
    base_stamp = 1_000.0  # sim clock epoch
    for tick in scenario(duration, hz):
        now = base_stamp + tick.t

        state.set_ai(angular=tick.ai_angular, linear=tick.ai_linear, now=now)

        # Confidence + err_px from servo status
        state.set_servo_status(err_px=tick.err_px, confidence=tick.confidence)
        state.set_high_cmd(tick.high_cmd)
        state.set_enable(tick.enable_lka)

        # Optionally simulate servo crash: only forward corr while fresh.
        if freeze_servo_after is None or tick.t < freeze_servo_after:
            state.set_correction(angular_raw=tick.corr_raw, now=now)
        # else: corr_stamp stays frozen → STALE guard should trip

        result = state.step(now)
        if result is not None:
            trace.append(TraceRow(t=tick.t, tick=tick, result=result))
    return trace


# ── Summary helpers ──────────────────────────────────────────────────────────


def summarize(trace: Iterable[TraceRow]) -> dict:
    rows = list(trace)
    if not rows:
        return {"frames": 0}
    masks = {}
    max_offset = 0.0
    max_delta = 0.0
    prev_out = 0.0
    for r in rows:
        masks[r.result.mask_reason.value] = masks.get(r.result.mask_reason.value, 0) + 1
        max_offset = max(max_offset, abs(r.result.offset))
        max_delta = max(max_delta, abs(r.result.angular_out - prev_out))
        prev_out = r.result.angular_out
    return {
        "frames": len(rows),
        "mask_counts": masks,
        "max_abs_offset": max_offset,
        "max_abs_step_delta": max_delta,
        "final_ema": rows[-1].result.ema_corr,
        "final_angular_out": rows[-1].result.angular_out,
    }


def write_csv(trace: Iterable[TraceRow], path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow([
            "t", "ai_angular", "corr_raw", "err_px", "confidence", "high_cmd",
            "enable_lka", "mask", "offset", "ema_corr", "angular_out",
        ])
        for r in trace:
            w.writerow([
                f"{r.t:.4f}", f"{r.tick.ai_angular:.4f}", f"{r.tick.corr_raw:.4f}",
                f"{r.tick.err_px:.1f}", f"{r.tick.confidence:.3f}", r.tick.high_cmd,
                int(r.tick.enable_lka), r.result.mask_reason.value,
                f"{r.result.offset:.4f}", f"{r.result.ema_corr:.4f}",
                f"{r.result.angular_out:.4f}",
            ])


# ── CLI ──────────────────────────────────────────────────────────────────────


def _main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scenario", required=True, choices=sorted(SCENARIOS),
                   help="Which scenario to run")
    p.add_argument("--duration", type=float, default=3.0)
    p.add_argument("--hz", type=float, default=30.0)
    p.add_argument("--csv", default=None,
                   help="Write trace to this CSV path (default: /tmp/lka_offline/<scenario>.csv)")
    p.add_argument("--freeze-servo-after", type=float, default=None,
                   help="Stop feeding servo correction after this many sim-seconds")
    args = p.parse_args()

    trace = run(
        args.scenario,
        duration=args.duration,
        hz=args.hz,
        freeze_servo_after=args.freeze_servo_after,
    )
    summary = summarize(trace)
    print(f"scenario={args.scenario}  {summary}")

    out_csv = args.csv or os.path.join("/tmp/lka_offline", f"{args.scenario}.csv")
    write_csv(trace, out_csv)
    print(f"wrote {out_csv}")


if __name__ == "__main__":
    _main()
