#!/usr/bin/env python3
"""Terminal live dashboard for ``/lka_fusion_state``.

SSH-friendly, zero extra deps (pure ANSI escape codes). Subscribes to the
Float32MultiArray snapshot published by ``lka_fusion_node`` and redraws an
in-place dashboard at ``refresh_hz`` (default 10 Hz — plenty for reading,
1/3 the wire rate so we drop frames cheaply instead of flickering).

Layout at a glance::

    lane_keep_assist — live fusion monitor                         21:15:04
    ────────────────────────────────────────────────────────────────────────
    mask:  NONE           enable: ON       high_cmd: FWD       fresh ✓
    ai.ang  +0.234 rad/s     corr_raw  -0.412    ema  -0.048
    offset  -0.009 rad/s     angular_out  +0.225   linear  0.450 m/s

    err_px  -146  │░░░░░░░░▓▓▓▓░░░░░░░░│   (deadband ±80)
    conf    0.83  │████████████████░░░░│   (threshold 0.60)

    ──  recent mask history  ───────────────────────────────────────────────
    last 5s: NONE 148  DEADBAND 2  (others 0)

Start alongside the fusion node::

    ros2 run lane_keep_assist lka_tui_node.py
"""

from __future__ import annotations

import os
import sys
import time
from collections import deque
from typing import Deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from lane_keep_assist.fusion import HIGH_CMD_FWD, HIGH_CMD_LEFT, HIGH_CMD_RIGHT, MaskReason
from lane_keep_assist.wire import FusionSnapshot, N_FIELDS


# ── ANSI helpers ────────────────────────────────────────────────────────────

CSI = "\x1b["
CLEAR = CSI + "2J"
HOME = CSI + "H"
HIDE = CSI + "?25l"
SHOW = CSI + "?25h"
RESET = CSI + "0m"
BOLD = CSI + "1m"
DIM = CSI + "2m"
RED = CSI + "31m"
GREEN = CSI + "32m"
YELLOW = CSI + "33m"
CYAN = CSI + "36m"


def _cmd_name(code: int) -> str:
    return {HIGH_CMD_FWD: "FWD", HIGH_CMD_RIGHT: "RIGHT", HIGH_CMD_LEFT: "LEFT"}.get(code, f"?{code}")


def _bar(value: float, lo: float, hi: float, width: int = 20) -> str:
    """Two-sided bar for signed values (0 → middle), one-sided otherwise."""
    value = max(lo, min(hi, value))
    if lo < 0 < hi:
        mid = width // 2
        span = max(abs(lo), abs(hi))
        filled = int(round(abs(value) / span * mid))
        if value >= 0:
            left = "░" * mid
            right = ("▓" * filled).ljust(mid, "░")
        else:
            left = ("░" * (mid - filled)) + ("▓" * filled)
            right = "░" * mid
        return "│" + left + right + "│"
    # one-sided (0 → hi)
    filled = int(round((value - lo) / max(hi - lo, 1e-9) * width))
    return "│" + ("█" * filled).ljust(width, "░") + "│"


# ── Node ────────────────────────────────────────────────────────────────────


class LKATuiNode(Node):
    def __init__(self) -> None:
        super().__init__("lka_tui_node")
        self.declare_parameter("refresh_hz", 10.0)
        self.declare_parameter("mask_window_s", 5.0)
        self.declare_parameter("deadband_err_px", 80.0)
        self.declare_parameter("confidence_threshold", 0.6)

        self.refresh_hz = float(self.get_parameter("refresh_hz").value)
        self.mask_window_s = float(self.get_parameter("mask_window_s").value)
        self.deadband_err_px = float(self.get_parameter("deadband_err_px").value)
        self.confidence_threshold = float(self.get_parameter("confidence_threshold").value)

        self._latest: FusionSnapshot | None = None
        self._last_rx: float = 0.0
        self._mask_history: Deque[tuple[float, MaskReason]] = deque()

        self.create_subscription(
            Float32MultiArray, "/lka_fusion_state", self._cb_state, 10
        )
        self.create_timer(1.0 / self.refresh_hz, self._redraw)

        # Initial screen setup. We deliberately leave the cursor hidden and
        # restore it in destroy_node so Ctrl-C returns a usable terminal.
        sys.stdout.write(HIDE + CLEAR)
        sys.stdout.flush()

    # ── Callbacks ────────────────────────────────────────────────────────

    def _cb_state(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < N_FIELDS:
            return  # wire mismatch — older publisher?
        try:
            snap = FusionSnapshot.unpack(msg.data)
        except ValueError:
            return
        self._latest = snap
        self._last_rx = time.time()
        self._mask_history.append((self._last_rx, snap.mask_reason))
        cutoff = self._last_rx - self.mask_window_s
        while self._mask_history and self._mask_history[0][0] < cutoff:
            self._mask_history.popleft()

    # ── Render ───────────────────────────────────────────────────────────

    def _redraw(self) -> None:
        lines = self._build_lines()
        # Repaint in-place: just return home, write, clear-to-end per line.
        sys.stdout.write(HOME)
        for line in lines:
            sys.stdout.write(line + CSI + "K\n")
        sys.stdout.write(CSI + "J")  # clear rest of screen (handles resize)
        sys.stdout.flush()

    def _build_lines(self) -> list[str]:
        now = time.time()
        ts = time.strftime("%H:%M:%S")
        header = f"{BOLD}lane_keep_assist — live fusion monitor{RESET}"
        pad = max(0, 72 - len(_strip_ansi(header)) - len(ts))
        out: list[str] = [header + " " * pad + ts, "─" * 72]

        if self._latest is None:
            out.append(f"{DIM}waiting for /lka_fusion_state …{RESET}")
            return out

        age = now - self._last_rx
        stale = age > 0.5
        snap = self._latest

        # ── Row 1: status flags ───────────────────────────────────────────
        mask_color = GREEN if snap.mask_reason is MaskReason.NONE else YELLOW
        if snap.mask_reason is MaskReason.DISABLED:
            mask_color = RED
        enable_txt = f"{GREEN}ON{RESET}" if snap.enable else f"{RED}OFF{RESET}"
        fresh_txt = f"{GREEN}fresh ✓{RESET}" if not stale else f"{RED}stale {age:.1f}s{RESET}"
        out.append(
            f"mask:  {mask_color}{snap.mask_reason.value.upper():<12}{RESET}"
            f"  enable: {enable_txt:<14}"
            f"  high_cmd: {_cmd_name(snap.high_cmd):<6}"
            f"  {fresh_txt}"
        )

        # ── Row 2/3: fusion scalars ──────────────────────────────────────
        out.append(
            f"ai.ang  {_sign(snap.ai_angular):>7} rad/s"
            f"    corr_raw {_sign(snap.corr_raw):>7}"
            f"    ema {_sign(snap.ema_corr):>7}"
        )
        offset_color = CYAN if abs(snap.offset) > 1e-3 else DIM
        out.append(
            f"offset {offset_color}{_sign(snap.offset):>7}{RESET} rad/s"
            f"    angular_out {_sign(snap.angular_out):>7}"
            f"    linear {snap.linear_out:>5.2f} m/s"
        )
        out.append("")

        # ── Bars: err_px and confidence ──────────────────────────────────
        err_bar = _bar(snap.err_px, -400, 400, width=20)
        deadband_note = (
            f"{DIM}(deadband ±{self.deadband_err_px:.0f}){RESET}"
            if abs(snap.err_px) < self.deadband_err_px
            else f"{DIM}(deadband ±{self.deadband_err_px:.0f}){RESET}"
        )
        out.append(f"err_px  {snap.err_px:>+5.0f}  {err_bar}   {deadband_note}")

        conf_bar = _bar(snap.confidence, 0.0, 1.0, width=20)
        conf_color = GREEN if snap.confidence >= self.confidence_threshold else RED
        out.append(
            f"conf    {conf_color}{snap.confidence:>4.2f}{RESET}  {conf_bar}"
            f"   {DIM}(threshold {self.confidence_threshold:.2f}){RESET}"
        )
        out.append("")

        # ── Mask history ──────────────────────────────────────────────────
        out.append(f"──  recent mask history  " + "─" * 47)
        counts: dict[MaskReason, int] = {}
        for _, r in self._mask_history:
            counts[r] = counts.get(r, 0) + 1
        if counts:
            parts: list[str] = []
            total = sum(counts.values())
            for r in MaskReason:
                n = counts.get(r, 0)
                if n == 0:
                    continue
                color = GREEN if r is MaskReason.NONE else YELLOW
                parts.append(f"{color}{r.value.upper()}{RESET} {n}")
            out.append(f"last {self.mask_window_s:.0f}s ({total} frames): " + "  ".join(parts))
        else:
            out.append(f"{DIM}(no data yet){RESET}")

        return out

    # ── Cleanup ──────────────────────────────────────────────────────────

    def destroy_node(self) -> bool:
        sys.stdout.write(SHOW + RESET + "\n")
        sys.stdout.flush()
        return super().destroy_node()


def _sign(x: float) -> str:
    return f"{x:+.3f}"


def _strip_ansi(s: str) -> str:
    out: list[str] = []
    i = 0
    while i < len(s):
        if s[i] == "\x1b" and i + 1 < len(s) and s[i + 1] == "[":
            j = s.find("m", i)
            if j == -1:
                break
            i = j + 1
            continue
        out.append(s[i])
        i += 1
    return "".join(out)


def main(args=None) -> None:
    # Disable output buffering so the dashboard feels instant over SSH.
    try:
        sys.stdout.reconfigure(line_buffering=False, write_through=True)  # py3.7+
    except Exception:
        pass

    rclpy.init(args=args)
    node = LKATuiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        # Force-show cursor in case destroy was skipped.
        os.write(1, (SHOW + RESET + "\n").encode())


if __name__ == "__main__":
    main()
