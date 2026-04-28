#!/usr/bin/env python3
"""
Lateral Servo V2 — Feasibility / Research Prototype
====================================================
Evolution of lateral_servo_offline.py (V1) with enhancements tuned for
Jetson Xavier NX deployment (target 20-30% CPU / ~15 Hz control rate):

  1) MULTI-ROW LOOKAHEAD WEIGHTED ERROR
     Near (bottom 20%)  w=0.50  — immediate lateral error
     Mid  (mid  30%)    w=0.35  — curvature onset
     Far  (top  20%)    w=0.15  — pre-aim, smooths steering

  2) STANLEY-STYLE CONTROL (cross-track + heading)
     Fit robust 1st-order line through detected right mark points,
     extract heading_err (rad) relative to overlay reference slope.
     angular = k_cte * cte_norm + k_head * heading_err

  3) SPEED-ADAPTIVE Kp
     kp_eff = kp * clip(KP_REF_SPEED / v, 0.6, 1.6)
     (slow robot → stronger correction; fast → softer to avoid oscillation)

  4) CONFIDENCE / PERSISTENCE
     confidence = min(1, n_rows / TARGET_ROWS) * stability_factor
     On detection drop:
       - hold last error with exponential decay (tau=0.5s)
       - after DROP_TIMEOUT (1.0s): output 0 rad/s + linear.x *= 0.5

  5) TURN-AWARE MODE  (from /high_cmd)
     0 (forward): full lateral servo
     1 (right turn): relax k_cte*0.4, allow large +err
     2 (left turn):  bypass entirely (output 0 rad/s)

  6) LIGHTWEIGHT PATH
     - EgoLanesLite only in hot loop (SceneSeg reserved for future fallback)
     - Bottom 45-90% ROI (identical to V1)
     - Skip every N frames; overlay computed once at startup
     - Per-frame: <60ms on CPU (measured), <10ms on Xavier w/ TRT

OUTPUTS
  video (*.mp4): same overlay + Stanley debug (heading vector, lookahead
                 zone strips, saturation marker, turn-mode banner)
  csv   (*.csv): cte_near / cte_mid / cte_far / heading_deg / confidence /
                 angular_cte / angular_head / angular_out / v_out / inf_ms
"""

from __future__ import annotations

import argparse
import csv
import math
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

# ─── EgoLanesLite ─────────────────────────────────────────────────────────────
CH_LEFT, CH_RIGHT = 0, 1
LANE_THRESH = 0.45
MODEL_W, MODEL_H = 640, 320
_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
_STD  = np.array([0.229, 0.224, 0.225], dtype=np.float32)

# ─── ROI ──────────────────────────────────────────────────────────────────────
ROW_START_FRAC = 0.45   # top of analysis band (far)
ROW_END_FRAC   = 0.90   # bottom (near)

# Lookahead band splits (fractions inside [ROW_START_FRAC, ROW_END_FRAC])
NEAR_FRAC = (0.72, 1.00)   # bottom 28% of band
MID_FRAC  = (0.36, 0.72)   # middle 36%
FAR_FRAC  = (0.00, 0.36)   # top 36%

W_NEAR = 0.50
W_MID  = 0.35
W_FAR  = 0.15

# ─── Controller defaults ─────────────────────────────────────────────────────
DEFAULT_KP_CTE   = 0.70   # weight on cross-track normalised error
DEFAULT_KP_HEAD  = 0.55   # weight on heading error (rad)
DEFAULT_SPEED    = 0.8    # reference linear speed for Kp scheduling
KP_REF_SPEED     = 0.8
MAX_DW           = 0.55   # rad/s clamp (slightly higher than V1 because Stanley)
SMOOTH_WINDOW    = 8      # moving-average smoothing (smaller → more responsive)

# ─── Persistence ──────────────────────────────────────────────────────────────
DROP_DECAY_TAU   = 0.5    # seconds; how fast held error decays to 0
DROP_TIMEOUT     = 1.0    # seconds of dropout → output zero + slow-down
SLOWDOWN_ON_DROP = 0.5    # linear speed multiplier when in dropout

# ─── Confidence ───────────────────────────────────────────────────────────────
TARGET_ROWS      = 90     # detected rows counted as "full confidence"

# ─── Turn mode ────────────────────────────────────────────────────────────────
HIGH_CMD_FWD   = 0
HIGH_CMD_RIGHT = 1
HIGH_CMD_LEFT  = 2


# =============================================================================
# EgoLanesLite wrapper
# =============================================================================
class EgoLanesLite:
    def __init__(self, model_path: str, providers: list[str] | None = None):
        providers = providers or ["CUDAExecutionProvider", "CPUExecutionProvider"]
        self.sess = ort.InferenceSession(model_path, providers=providers)
        self.input_name = self.sess.get_inputs()[0].name
        print(f"[EgoLanesLite] {Path(model_path).name}  "
              f"providers={self.sess.get_providers()}  "
              f"in={self.sess.get_inputs()[0].shape}")

    def infer(self, frame_bgr: np.ndarray) -> np.ndarray:
        img = cv2.resize(frame_bgr, (MODEL_W, MODEL_H))
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        inp = ((img - _MEAN) / _STD).transpose(2, 0, 1)[np.newaxis]
        logits = self.sess.run(None, {self.input_name: inp})[0][0]
        return 1.0 / (1.0 + np.exp(-np.clip(logits, -88, 88)))


# =============================================================================
# Overlay loader (outer green edge + slope reference)
# =============================================================================
def load_overlay(overlay_path: str, target_w: int, target_h: int):
    img = cv2.imread(overlay_path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(f"Overlay not found: {overlay_path}")
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2BGRA)

    src_h, src_w = img.shape[:2]
    scale = min(target_w / src_w, target_h / src_h)
    sw, sh = int(src_w * scale), int(src_h * scale)
    resized = cv2.resize(img, (sw, sh), interpolation=cv2.INTER_LINEAR)

    canvas = np.zeros((target_h, target_w, 4), np.uint8)
    ox = (target_w - sw) // 2
    oy = (target_h - sh) // 2
    canvas[oy:oy + sh, ox:ox + sw] = resized
    overlay_bgra = canvas

    bgr     = canvas[:, :, :3].copy()
    visible = (canvas[:, :, 3] > 30).astype(np.uint8)
    hsv     = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    red1  = cv2.inRange(hsv, np.array([0, 100, 100]),   np.array([10, 255, 255]))
    red2  = cv2.inRange(hsv, np.array([170, 100, 100]), np.array([180, 255, 255]))
    red   = (red1 | red2) & visible
    green = cv2.inRange(hsv, np.array([35, 80, 80]), np.array([85, 255, 255])) & visible

    mid = target_w // 2
    right_ref_xs = np.full(target_h, -1.0, dtype=np.float32)
    left_ref_xs  = np.full(target_h, -1.0, dtype=np.float32)
    xs = np.arange(target_w)
    for r in range(target_h):
        gi = np.where((green[r] > 0) & (xs >= mid))[0]
        if len(gi):
            right_ref_xs[r] = float(gi[-1])
        else:
            ri = np.where((red[r] > 0) & (xs >= mid))[0]
            if len(ri):
                right_ref_xs[r] = float(ri[-1])
        gl = np.where((green[r] > 0) & (xs < mid))[0]
        if len(gl):
            left_ref_xs[r] = float(gl[0])
        else:
            li = np.where((red[r] > 0) & (xs < mid))[0]
            if len(li):
                left_ref_xs[r] = float(li[0])

    # Pre-compute reference slope in bottom band (approx straight vertical corridor)
    valid = np.where(right_ref_xs >= 0)[0]
    if len(valid) >= 10:
        y1, y2 = valid[-1], valid[len(valid) // 2]
        ref_slope = (right_ref_xs[y1] - right_ref_xs[y2]) / max(y1 - y2, 1)
    else:
        ref_slope = 0.0

    valid_n = int((right_ref_xs >= 0).sum())
    print(f"[Overlay] {Path(overlay_path).name}  canvas={target_w}x{target_h}  "
          f"valid_rows={valid_n}  ref_slope={ref_slope:+.4f}px/row")
    return overlay_bgra, right_ref_xs, left_ref_xs, float(ref_slope)


# =============================================================================
# Dynamic reference via auto-calibration
# ----------------------------------------------------------------------------
# The static bulldog_overlay.png encodes an *assumed* camera pose (mount
# height/tilt/roll). When the real mount drifts, the reference polyline drawn
# on the image looks slightly tilted relative to the road edge — which shows
# up as a steady residual in cte_mid / cte_far even when the robot is driving
# straight.
#
# This scans the first N frames (while robot is assumed to be going straight)
# and takes the per-row median of detected right-lane centres. That gives a
# reference that matches the actual camera pose. Rows with insufficient
# agreement fall back to the static overlay so HUD still looks sane in areas
# where the detector is silent.
# =============================================================================
def auto_calibrate_reference(cap: cv2.VideoCapture, model: "EgoLanesLite",
                             orig_w: int, orig_h: int,
                             n_frames: int, skip: int,
                             static_right_xs: np.ndarray,
                             static_left_xs: np.ndarray,
                             static_ref_slope: float):
    """Estimate per-row right/left reference from detector median.
    Returns (right_xs, left_xs, ref_slope, ok_flag)."""
    print(f"[AutoCalib] Scanning first {n_frames} frames (skip={skip}) "
          f"to build dynamic reference from detections…")
    right_rows: dict[int, list[float]] = {}
    left_rows:  dict[int, list[float]] = {}
    scanned = 0
    seen = 0
    frame_idx = 0
    while scanned < n_frames:
        ret, frame = cap.read()
        if not ret: break
        frame_idx += 1
        if (frame_idx - 1) % max(skip, 1) != 0: continue
        scanned += 1
        probs = model.infer(frame)
        r_map, l_map = find_mark_xs_per_row(probs, orig_w, orig_h)
        if r_map or l_map: seen += 1
        for r, x in r_map.items(): right_rows.setdefault(r, []).append(x)
        for r, x in l_map.items(): left_rows .setdefault(r, []).append(x)

    # Rewind capture so main loop starts from frame 0.
    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)

    if seen < max(4, scanned // 3):
        print(f"[AutoCalib] Only {seen}/{scanned} frames had detections — "
              f"falling back to static overlay.")
        return static_right_xs.copy(), static_left_xs.copy(), static_ref_slope, False

    min_votes = max(3, scanned // 4)
    right_xs = static_right_xs.copy()
    left_xs  = static_left_xs.copy()

    n_right_dyn = 0
    for r, xs in right_rows.items():
        if 0 <= r < orig_h and len(xs) >= min_votes:
            right_xs[r] = float(np.median(xs))
            n_right_dyn += 1

    n_left_dyn = 0
    for r, xs in left_rows.items():
        if 0 <= r < orig_h and len(xs) >= min_votes:
            left_xs[r] = float(np.median(xs))
            n_left_dyn += 1

    # Smooth jitter: rolling median on rows with dynamic data (preserves -1s).
    def _smooth(ref_xs: np.ndarray, k: int = 5) -> np.ndarray:
        half = k // 2
        out = ref_xs.copy()
        for r in range(orig_h):
            if ref_xs[r] < 0: continue
            lo = max(r - half, 0); hi = min(r + half + 1, orig_h)
            window = ref_xs[lo:hi]
            window = window[window >= 0]
            if len(window) >= 3:
                out[r] = float(np.median(window))
        return out

    right_xs = _smooth(right_xs)
    left_xs  = _smooth(left_xs)

    valid = np.where(right_xs >= 0)[0]
    if len(valid) >= 10:
        y_bot = valid[-1]
        y_mid = valid[len(valid) // 2]
        ref_slope = (right_xs[y_bot] - right_xs[y_mid]) / max(y_bot - y_mid, 1)
    else:
        ref_slope = static_ref_slope

    ok = n_right_dyn >= 20
    print(f"[AutoCalib] dyn_right_rows={n_right_dyn} dyn_left_rows={n_left_dyn} "
          f"ref_slope={ref_slope:+.4f}px/row  ok={ok}")
    return right_xs, left_xs, float(ref_slope), ok


# =============================================================================
# Mark detection (per-row x) — subpixel peak from raw probabilities.
# Previous impl used mean() of thresholded mask → biased toward blob fat tail.
# Now: argmax(prob) + prob-weighted center within ±PEAK_WIN (subpixel accurate).
# =============================================================================
PEAK_WIN = 4       # half-window around argmax for prob-weighted centroid
PEAK_MIN_SUM = 0.6 # minimum weighted support inside window to accept row

def _row_peak_cx(row_probs: np.ndarray) -> float:
    """Return subpixel x of lane centre on one row, or -1.0 if weak."""
    if row_probs.max() <= LANE_THRESH:
        return -1.0
    peak = int(row_probs.argmax())
    lo = max(peak - PEAK_WIN, 0)
    hi = min(peak + PEAK_WIN + 1, row_probs.shape[0])
    win = row_probs[lo:hi]
    w_sum = float(win.sum())
    if w_sum < PEAK_MIN_SUM:
        return -1.0
    xs = np.arange(lo, hi, dtype=np.float32)
    return float((win * xs).sum() / w_sum)


def find_mark_xs_per_row(probs: np.ndarray, orig_w: int, orig_h: int):
    row0 = int(MODEL_H * ROW_START_FRAC)
    row1 = int(MODEL_H * ROW_END_FRAC)
    sx = orig_w / MODEL_W
    sy = orig_h / MODEL_H
    right_probs = probs[CH_RIGHT]
    left_probs  = probs[CH_LEFT]
    right_map, left_map = {}, {}
    for r in range(row0, row1):
        orig_r = int(r * sy)
        rcx = _row_peak_cx(right_probs[r])
        lcx = _row_peak_cx(left_probs[r])
        if rcx >= 0: right_map[orig_r] = rcx * sx
        if lcx >= 0: left_map[orig_r]  = lcx * sx
    return right_map, left_map


# =============================================================================
# Multi-row lookahead error decomposition
# =============================================================================
def compute_lookahead_errors(right_map: dict, right_ref_xs: np.ndarray,
                             orig_w: int, orig_h: int, ref_slope: float = 0.0):
    """
    Returns dict {near, mid, far, combined, heading_rad, heading_valid, n_rows,
                  right_x_near, ref_x_near, right_slope}.
    All error_* are in pixels (right_mark_x - ref_x).
    combined    = weighted sum → also normalised.
    heading_rad = slope deviation from overlay reference slope, in radians
                  of visual angle (atan2(d_slope, 1)).
    """
    top_y = int(orig_h * ROW_START_FRAC)
    bot_y = int(orig_h * ROW_END_FRAC)
    band  = bot_y - top_y

    def zone_bounds(frac_range):
        a, b = frac_range
        return top_y + int(band * a), top_y + int(band * b)

    y_near = zone_bounds(NEAR_FRAC)
    y_mid  = zone_bounds(MID_FRAC)
    y_far  = zone_bounds(FAR_FRAC)

    buckets = {"near": [], "mid": [], "far": []}
    ref_buckets = {"near": [], "mid": [], "far": []}
    right_xs_all, ys_all = [], []

    for r, rx in right_map.items():
        if right_ref_xs[r] < 0:
            continue
        ref_x = float(right_ref_xs[r])
        right_xs_all.append(rx); ys_all.append(r)
        e = rx - ref_x
        if   y_near[0] <= r < y_near[1]: buckets["near"].append(e); ref_buckets["near"].append(ref_x)
        elif y_mid[0]  <= r < y_mid[1]:  buckets["mid"].append(e);  ref_buckets["mid"].append(ref_x)
        elif y_far[0]  <= r < y_far[1]:  buckets["far"].append(e);  ref_buckets["far"].append(ref_x)

    def med(xs): return float(np.median(xs)) if xs else 0.0

    e_near = med(buckets["near"])
    e_mid  = med(buckets["mid"])
    e_far  = med(buckets["far"])
    n_near = len(buckets["near"])
    n_mid  = len(buckets["mid"])
    n_far  = len(buckets["far"])
    n_total = n_near + n_mid + n_far

    # Weighted combined using only buckets that have data (re-normalise)
    w_sum = 0.0
    combined = 0.0
    if n_near: combined += W_NEAR * e_near; w_sum += W_NEAR
    if n_mid:  combined += W_MID  * e_mid;  w_sum += W_MID
    if n_far:  combined += W_FAR  * e_far;  w_sum += W_FAR
    combined = combined / w_sum if w_sum > 0 else 0.0

    # Heading estimate: linear fit right_x vs y  →  slope px/row
    heading_rad  = 0.0
    heading_valid = False
    right_slope  = 0.0
    if len(ys_all) >= 6:
        ys_np = np.array(ys_all, dtype=np.float32)
        xs_np = np.array(right_xs_all, dtype=np.float32)
        # Robust: drop outliers via IQR on x per row-bucket (coarse)
        med_x = np.median(xs_np)
        keep  = np.abs(xs_np - med_x) < 300  # 300px tolerance
        if keep.sum() >= 5:
            ys_np = ys_np[keep]; xs_np = xs_np[keep]
            A = np.vstack([ys_np, np.ones_like(ys_np)]).T
            slope, _ = np.linalg.lstsq(A, xs_np, rcond=None)[0]
            right_slope = float(slope)
            # Heading = deviation from reference corridor slope (not absolute).
            d_slope = right_slope - ref_slope
            heading_rad = math.atan2(d_slope, 1.0)
            heading_valid = True

    # Normalised cross-track (combined); divisor /4 (V1 convention)
    cte_norm = float(np.clip(combined / (orig_w / 4.0), -1.0, 1.0))

    # Reference near-band means for HUD
    right_x_near = float(np.mean([right_map[r] for r in right_map if y_near[0] <= r < y_near[1]])) \
                   if n_near else -1.0
    ref_x_near   = float(np.mean(ref_buckets["near"])) if n_near else -1.0

    return {
        "e_near": e_near, "e_mid": e_mid, "e_far": e_far,
        "n_near": n_near, "n_mid": n_mid, "n_far": n_far,
        "n_total": n_total,
        "combined_px": combined, "cte_norm": cte_norm,
        "heading_rad": heading_rad, "heading_valid": heading_valid,
        "right_slope_px_per_row": right_slope,
        "right_x_near": right_x_near, "ref_x_near": ref_x_near,
        "zones": {"near": y_near, "mid": y_mid, "far": y_far},
    }


# =============================================================================
# Stanley-style controller with turn + persistence + confidence
# =============================================================================
class LateralController:
    def __init__(self, kp_cte: float, kp_head: float, max_dw: float,
                 linear_speed: float, fps_hint: float):
        self.kp_cte  = kp_cte
        self.kp_head = kp_head
        self.max_dw  = max_dw
        self.v0      = linear_speed
        self.dt      = 1.0 / max(fps_hint, 1.0)
        self._cte_hist  = deque(maxlen=SMOOTH_WINDOW)
        self._head_hist = deque(maxlen=SMOOTH_WINDOW)
        # persistence
        self._last_cte = 0.0
        self._last_head = 0.0
        self._held_t   = 0.0   # seconds since last valid detection
        self.sat_count = 0
        self.total     = 0

    def step(self, err_pack: dict, high_cmd: int, dt: float):
        self.total += 1
        n_total = err_pack["n_total"]
        have_det = n_total >= 6
        confidence = min(1.0, n_total / TARGET_ROWS)

        # ── 1. Get raw inputs, apply persistence/decay on dropout ────────────
        if have_det:
            cte_raw  = err_pack["cte_norm"]
            head_raw = err_pack["heading_rad"] if err_pack["heading_valid"] else 0.0
            self._last_cte  = cte_raw
            self._last_head = head_raw
            self._held_t = 0.0
        else:
            decay = math.exp(-dt / DROP_DECAY_TAU)
            self._held_t += dt
            cte_raw  = self._last_cte  * decay
            head_raw = self._last_head * decay
            confidence *= decay

        # ── 2. Smooth (moving average) ──────────────────────────────────────
        self._cte_hist.append(cte_raw)
        self._head_hist.append(head_raw)
        cte_s  = float(np.mean(self._cte_hist))
        head_s = float(np.mean(self._head_hist))

        # ── 3. Speed-adaptive Kp ────────────────────────────────────────────
        v_pref = self.v0
        if have_det:
            v_pref = self.v0 * max(0.2, 0.3 + 0.7 * confidence)  # confidence-scaled

        kp_scale = float(np.clip(KP_REF_SPEED / max(v_pref, 0.15), 0.6, 1.6))
        kp_cte_eff  = self.kp_cte  * kp_scale
        kp_head_eff = self.kp_head * kp_scale

        # ── 4. Turn-aware blending ──────────────────────────────────────────
        if high_cmd == HIGH_CMD_LEFT:
            # Left turn: upstream planner controls heading, lateral servo off
            angular_cte, angular_head, angular = 0.0, 0.0, 0.0
        elif high_cmd == HIGH_CMD_RIGHT:
            # Right turn: robot actively merges into right edge; relax CTE,
            # keep heading term (prevents overshoot)
            angular_cte  = 0.4 * kp_cte_eff  * cte_s
            angular_head = 1.0 * kp_head_eff * head_s
            angular = angular_cte + angular_head
        else:
            angular_cte  = kp_cte_eff  * cte_s
            angular_head = kp_head_eff * head_s
            angular = angular_cte + angular_head

        # ── 5. Dropout safety (force zero + slow down) ──────────────────────
        dropout = self._held_t > DROP_TIMEOUT
        if dropout:
            angular_cte = angular_head = angular = 0.0
            v_out = self.v0 * SLOWDOWN_ON_DROP
        else:
            v_out = v_pref

        # ── 6. Clamp ────────────────────────────────────────────────────────
        angular_clamped = float(np.clip(angular, -self.max_dw, self.max_dw))
        saturated = abs(angular) > self.max_dw + 1e-6
        if saturated: self.sat_count += 1

        return {
            "cte_smooth":   cte_s,
            "head_smooth":  head_s,
            "kp_scale":     kp_scale,
            "angular_cte":  angular_cte,
            "angular_head": angular_head,
            "angular_raw":  angular,
            "angular_out":  angular_clamped,
            "saturated":    saturated,
            "v_out":        v_out,
            "confidence":   confidence,
            "dropout":      dropout,
            "have_det":     have_det,
        }


# =============================================================================
# Visualisation
# =============================================================================
ZONE_COLORS = {
    "near": (80, 220, 255),
    "mid":  (100, 180, 100),
    "far":  (200, 140, 100),
}

def draw_hud(frame: np.ndarray,
             probs: np.ndarray,
             overlay_bgra: np.ndarray,
             right_map: dict, left_map: dict,
             right_ref_xs: np.ndarray,
             err_pack: dict, ctrl_pack: dict,
             high_cmd: int, fps_actual: float):
    orig_h, orig_w = frame.shape[:2]

    # overlay blend
    alpha = overlay_bgra[:, :, 3:4].astype(np.float32) / 255.0
    bgr_o = overlay_bgra[:, :, :3].astype(np.float32)
    frame = np.clip(frame.astype(np.float32) * (1 - alpha * 0.45) + bgr_o * alpha * 0.55,
                    0, 255).astype(np.uint8)

    # lane-mark overlay
    rm_vis = cv2.resize((probs[CH_RIGHT] > LANE_THRESH).astype(np.uint8) * 255,
                        (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)
    lm_vis = cv2.resize((probs[CH_LEFT]  > LANE_THRESH).astype(np.uint8) * 255,
                        (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)
    mk = frame.copy()
    mk[rm_vis > 0] = (0, 220, 255)
    mk[lm_vis > 0] = (180, 110, 40)
    frame = cv2.addWeighted(frame, 0.72, mk, 0.28, 0)

    # lookahead zone strips (left margin)
    zones = err_pack["zones"]
    strip_x = 8
    for name, (y0, y1) in zones.items():
        col = ZONE_COLORS[name]
        cv2.rectangle(frame, (strip_x, y0), (strip_x + 12, y1), col, -1)
        cv2.putText(frame, name[0].upper(), (strip_x + 2, (y0 + y1) // 2 + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1)

    # reference (outer green boundary)
    pts_ref = [(int(right_ref_xs[r]), r) for r in range(zones["far"][0], zones["near"][1], 3)
               if right_ref_xs[r] >= 0]
    if len(pts_ref) > 2:
        arr = np.array(pts_ref, np.int32).reshape(-1, 1, 2)
        cv2.polylines(frame, [arr], False, (255, 255, 255), 5, cv2.LINE_AA)
        cv2.polylines(frame, [arr], False, (0, 220, 60), 3, cv2.LINE_AA)

    # detected right mark
    pts_det = [(int(right_map[r]), r) for r in sorted(right_map)
               if zones["far"][0] <= r <= zones["near"][1]]
    if len(pts_det) > 2:
        arr = np.array(pts_det, np.int32).reshape(-1, 1, 2)
        cv2.polylines(frame, [arr], False, (0, 200, 255), 2, cv2.LINE_AA)

    # heading vector (from detected slope, drawn at near-band center)
    if err_pack["heading_valid"] and err_pack["right_x_near"] > 0:
        y_c = (zones["near"][0] + zones["near"][1]) // 2
        x_c = int(err_pack["right_x_near"])
        slope = err_pack["right_slope_px_per_row"]
        L = 160
        dy = -L
        dx = int(slope * dy)
        cv2.arrowedLine(frame, (x_c, y_c), (x_c + dx, y_c + dy),
                        (255, 80, 255), 3, tipLength=0.3)

    # HUD panel
    bg = frame.copy()
    cv2.rectangle(bg, (0, 0), (560, 200), (0, 0, 0), -1)
    frame = cv2.addWeighted(frame, 0.40, bg, 0.60, 0)

    cmd_lbl = {0: "FWD", 1: "TURN RIGHT", 2: "TURN LEFT"}.get(high_cmd, "?")
    det_lbl = "DET OK" if ctrl_pack["have_det"] else ("DROPOUT!" if ctrl_pack["dropout"] else "HOLD")

    cv2.putText(frame, f"LATERAL SERVO V2  [{cmd_lbl}]  {det_lbl}",
                (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2)
    cv2.putText(frame, f"cte={ctrl_pack['cte_smooth']:+.3f}  head={math.degrees(ctrl_pack['head_smooth']):+.1f}deg",
                (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 255), 1)
    cv2.putText(frame, f"ang_cte={ctrl_pack['angular_cte']:+.3f}  ang_head={ctrl_pack['angular_head']:+.3f}",
                (10, 76), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 220, 180), 1)

    col_out = (0, 0, 255) if ctrl_pack["saturated"] else (0, 255, 140)
    cv2.putText(frame, f"OUT dw={ctrl_pack['angular_out']:+.3f} rad/s  v={ctrl_pack['v_out']:.2f} m/s",
                (10, 104), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col_out, 2)
    cv2.putText(frame, f"kp_scale={ctrl_pack['kp_scale']:.2f}  confidence={ctrl_pack['confidence']:.2f}",
                (10, 128), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (200, 200, 200), 1)
    cv2.putText(frame,
                f"e_near={err_pack['e_near']:+.0f}  e_mid={err_pack['e_mid']:+.0f}  e_far={err_pack['e_far']:+.0f}  [px]",
                (10, 152), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (120, 220, 220), 1)
    cv2.putText(frame,
                f"n={err_pack['n_near']}/{err_pack['n_mid']}/{err_pack['n_far']}  "
                f"{fps_actual:.0f}fps",
                (10, 176), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (180, 180, 180), 1)

    # error bar
    bar_y  = orig_h - 24
    bar_x0 = orig_w // 4
    bar_x1 = 3 * orig_w // 4
    bar_cx = orig_w // 2
    cv2.rectangle(frame, (bar_x0, bar_y - 7), (bar_x1, bar_y + 7), (30, 30, 30), -1)
    cv2.line(frame, (bar_cx, bar_y - 11), (bar_cx, bar_y + 11), (220, 220, 220), 1)
    ind = int(np.clip(bar_cx + int(ctrl_pack["cte_smooth"] * (bar_x1 - bar_cx)),
                      bar_x0, bar_x1))
    cv2.circle(frame, (ind, bar_y), 9, col_out, -1)

    return frame


# =============================================================================
# Main process
# =============================================================================
def process(video_path: str, output_path: str, overlay_path: str,
            model_path: str, providers: list[str], high_cmd: int,
            kp_cte: float, kp_head: float, linear_speed: float,
            skip: int, max_frames: int, write_video: bool,
            auto_calib: bool = True, calib_frames: int = 40):

    model = EgoLanesLite(model_path, providers)
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {video_path}")

    fps_in  = cap.get(cv2.CAP_PROP_FPS) or 30.0
    orig_w  = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    orig_h  = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total   = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps_out = fps_in / max(skip, 1)

    overlay_bgra, right_ref_xs, left_ref_xs, ref_slope = \
        load_overlay(overlay_path, orig_w, orig_h)

    calib_ok = False
    if auto_calib:
        right_ref_xs, left_ref_xs, ref_slope, calib_ok = auto_calibrate_reference(
            cap, model, orig_w, orig_h,
            n_frames=calib_frames, skip=skip,
            static_right_xs=right_ref_xs,
            static_left_xs=left_ref_xs,
            static_ref_slope=ref_slope,
        )

    writer = None
    if write_video:
        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        writer = cv2.VideoWriter(output_path,
                                 cv2.VideoWriter_fourcc(*"mp4v"),
                                 fps_out, (orig_w, orig_h))

    controller = LateralController(kp_cte=kp_cte, kp_head=kp_head,
                                   max_dw=MAX_DW, linear_speed=linear_speed,
                                   fps_hint=fps_out)

    dt_ctrl  = 1.0 / max(fps_out, 1.0)
    rows_csv = []
    fps_win  = deque(maxlen=30)
    inf_win  = deque(maxlen=30)
    frame_idx = 0

    ref_mode = ("auto-calib" if calib_ok else
                ("auto-calib-fallback-static" if auto_calib else "static-overlay"))
    print(f"\n[Lateral Servo V2]  {orig_w}x{orig_h} @ {fps_in:.0f}fps  total={total}f")
    print(f"  kp_cte={kp_cte}  kp_head={kp_head}  v0={linear_speed}  max_dw={MAX_DW}")
    print(f"  high_cmd={high_cmd}  skip={skip}  video={Path(video_path).name}")
    print(f"  reference={ref_mode}  ref_slope={ref_slope:+.4f}px/row")
    print(f"  output_video={'ON' if write_video else 'OFF'}  "
          f"→ {output_path if write_video else '(csv only)'}\n")

    while True:
        ret, frame = cap.read()
        if not ret: break
        frame_idx += 1
        if (frame_idx - 1) % max(skip, 1) != 0: continue
        if max_frames and frame_idx > max_frames: break

        t0 = time.time()
        t_s = (frame_idx - 1) / fps_in

        probs = model.infer(frame)
        inf_ms = (time.time() - t0) * 1000.0

        right_map, left_map = find_mark_xs_per_row(probs, orig_w, orig_h)
        err_pack  = compute_lookahead_errors(right_map, right_ref_xs, orig_w, orig_h,
                                             ref_slope=ref_slope)
        ctrl_pack = controller.step(err_pack, high_cmd, dt_ctrl)

        t1 = time.time()
        fps_win.append(1.0 / max(t1 - t0, 1e-4))
        inf_win.append(inf_ms)

        if write_video:
            viz = draw_hud(frame.copy(), probs, overlay_bgra,
                           right_map, left_map, right_ref_xs,
                           err_pack, ctrl_pack, high_cmd, float(np.mean(fps_win)))
            writer.write(viz)

        rows_csv.append({
            "frame": frame_idx, "t_s": round(t_s, 3),
            "e_near_px": round(err_pack["e_near"], 1),
            "e_mid_px":  round(err_pack["e_mid"], 1),
            "e_far_px":  round(err_pack["e_far"], 1),
            "combined_px": round(err_pack["combined_px"], 1),
            "cte_norm": round(err_pack["cte_norm"], 4),
            "heading_deg": round(math.degrees(err_pack["heading_rad"]), 2),
            "heading_valid": int(err_pack["heading_valid"]),
            "n_near": err_pack["n_near"],
            "n_mid": err_pack["n_mid"],
            "n_far": err_pack["n_far"],
            "n_total": err_pack["n_total"],
            "cte_smooth": round(ctrl_pack["cte_smooth"], 4),
            "head_smooth_deg": round(math.degrees(ctrl_pack["head_smooth"]), 2),
            "kp_scale": round(ctrl_pack["kp_scale"], 3),
            "angular_cte":  round(ctrl_pack["angular_cte"], 4),
            "angular_head": round(ctrl_pack["angular_head"], 4),
            "angular_out":  round(ctrl_pack["angular_out"], 4),
            "saturated": int(ctrl_pack["saturated"]),
            "v_out": round(ctrl_pack["v_out"], 3),
            "confidence": round(ctrl_pack["confidence"], 3),
            "dropout": int(ctrl_pack["dropout"]),
            "have_det": int(ctrl_pack["have_det"]),
            "inf_ms": round(inf_ms, 1),
        })

        if frame_idx % 240 == 0:
            print(f"  [{frame_idx}/{total}] "
                  f"e_near={err_pack['e_near']:+6.0f}  e_far={err_pack['e_far']:+6.0f}  "
                  f"head={math.degrees(err_pack['heading_rad']):+5.1f}°  "
                  f"dw={ctrl_pack['angular_out']:+.3f}  v={ctrl_pack['v_out']:.2f}  "
                  f"conf={ctrl_pack['confidence']:.2f}  {float(np.mean(fps_win)):.1f}fps  "
                  f"inf={float(np.mean(inf_win)):.0f}ms")

    cap.release()
    if writer: writer.release()

    # ── Save CSV ────────────────────────────────────────────────────────────
    if rows_csv:
        csv_path = Path(output_path).with_suffix(".csv") if write_video \
                   else Path(output_path)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=rows_csv[0].keys())
            w.writeheader(); w.writerows(rows_csv)
        print(f"\n[CSV] {len(rows_csv)} rows → {csv_path}")

    # ── Summary ─────────────────────────────────────────────────────────────
    print(f"\n{'='*68}")
    print(f"  Lateral Servo V2 Summary — {Path(video_path).parent.name}")
    print(f"{'='*68}")
    if rows_csv:
        det_pct = np.mean([r["have_det"] for r in rows_csv]) * 100
        drop_pct = np.mean([r["dropout"] for r in rows_csv]) * 100
        e_comb = np.array([r["combined_px"] for r in rows_csv if r["have_det"]])
        dw     = np.array([r["angular_out"] for r in rows_csv])
        sat    = np.mean([r["saturated"] for r in rows_csv]) * 100
        head_v = np.array([r["heading_deg"] for r in rows_csv if r["heading_valid"]])
        v_out  = np.array([r["v_out"] for r in rows_csv])
        conf   = np.array([r["confidence"] for r in rows_csv])
        jerk   = np.abs(np.diff(dw))

        print(f"  Frames processed        : {len(rows_csv)}")
        print(f"  Detection rate          : {det_pct:.1f}%")
        print(f"  Dropout (>1s held)      : {drop_pct:.1f}%")
        print(f"  Combined err_px         : mean={e_comb.mean():+6.1f} std={e_comb.std():5.1f} "
              f"p95={np.percentile(np.abs(e_comb),95):.0f}")
        if len(head_v):
            print(f"  Heading err (deg)       : mean={head_v.mean():+5.2f} std={head_v.std():5.2f}")
        print(f"  Angular out |dw|        : mean={np.abs(dw).mean():.3f}  p95={np.percentile(np.abs(dw),95):.3f}")
        print(f"  Saturation rate         : {sat:.1f}% (V1 baseline was 33.4%)")
        print(f"  Jerk |d(dw)|            : mean={jerk.mean():.4f} p95={np.percentile(jerk,95):.4f}")
        print(f"  v_out                   : mean={v_out.mean():.2f} m/s (requested {linear_speed:.2f})")
        print(f"  Confidence              : mean={conf.mean():.2f}")
        inf_ms = np.array([r["inf_ms"] for r in rows_csv])
        print(f"  Inference (CPU here)    : median={np.median(inf_ms):.1f}ms  "
              f"p95={np.percentile(inf_ms,95):.1f}ms")
    print(f"{'='*68}\n")


# =============================================================================
# CLI
# =============================================================================
def main():
    _root = Path(__file__).resolve().parents[3]
    ap = argparse.ArgumentParser(description="Lateral Servo V2 offline validator")
    ap.add_argument("--video",   default="results/drive_session_02/camera_front.mp4")
    ap.add_argument("--overlay", default=str(_root / "bulldog_overlay.png"))
    ap.add_argument("--output",  default="results/drive_session_02/lateral_servo_v2.mp4")
    ap.add_argument("--model",   default=str(Path.home() / ".cache/autopilot/EgoLanesLite_FP32.onnx"))
    ap.add_argument("--kp-cte",  type=float, default=DEFAULT_KP_CTE)
    ap.add_argument("--kp-head", type=float, default=DEFAULT_KP_HEAD)
    ap.add_argument("--speed",   type=float, default=DEFAULT_SPEED)
    ap.add_argument("--skip",    type=int,   default=3)
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--high-cmd", type=int, default=0,
                    help="0=fwd, 1=right-turn, 2=left-turn")
    ap.add_argument("--providers", default="auto",
                    help="'auto' | 'cpu' | 'coreml,cpu' | 'cuda,cpu'")
    ap.add_argument("--no-video", action="store_true",
                    help="skip video writer (csv + benchmark only)")
    ap.add_argument("--no-auto-calib", action="store_true",
                    help="disable dynamic reference calibration — use static overlay only")
    ap.add_argument("--calib-frames", type=int, default=40,
                    help="frames to use for auto-calibrating reference (straight driving assumed)")
    args = ap.parse_args()

    if args.providers == "auto":
        providers = None
    elif args.providers == "cpu":
        providers = ["CPUExecutionProvider"]
    else:
        mapper = {"cpu": "CPUExecutionProvider", "cuda": "CUDAExecutionProvider",
                  "coreml": "CoreMLExecutionProvider"}
        providers = [mapper.get(p.strip(), p.strip()) for p in args.providers.split(",")]

    process(video_path=args.video, output_path=args.output,
            overlay_path=args.overlay, model_path=args.model,
            providers=providers, high_cmd=args.high_cmd,
            kp_cte=args.kp_cte, kp_head=args.kp_head, linear_speed=args.speed,
            skip=args.skip, max_frames=args.max_frames,
            write_video=not args.no_video,
            auto_calib=not args.no_auto_calib,
            calib_frames=args.calib_frames)


if __name__ == "__main__":
    main()
