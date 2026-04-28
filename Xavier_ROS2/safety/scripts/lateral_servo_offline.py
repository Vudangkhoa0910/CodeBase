#!/usr/bin/env python3
"""
Lateral Servo — Visual Lane Keeping (Offline Validator)
========================================================
Sử dụng bulldog_overlay.png (cùng cách tạo video safety) làm đường tham chiếu.

Cách hoạt động:
  1. Load bulldog_overlay.png → extract outer right green edge (cạnh ngoài cùng
     của dải xanh corridor phải) → x_ref[row] (per-row reference)
  2. Blend overlay lên frame giống hệt safety video
  3. EgoLanesLite detect vạch phải → right_mark_x trung bình theo row
  4. error_px = right_mark_x − x_ref_at_row
       > 0 → robot cần quẹo phải (lệch ra ngoài)
       < 0 → robot cần quẹo trái  (lệch vào trong)
       ≈ 0 → đường vàng khớp cạnh ngoài corridor → đúng vị trí

Usage:
    python3 lateral_servo_offline.py \\
        --video   results/drive_session_02/camera_front.mp4 \\
        --overlay bulldog_overlay.png \\
        --output  results/drive_session_02/lateral_servo.mp4
"""

import argparse
import csv
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

# ─── EgoLanesLite ─────────────────────────────────────────────────────────────
CH_LEFT  = 0
CH_RIGHT = 1
LANE_THRESH = 0.45

# ─── Servo defaults ───────────────────────────────────────────────────────────
DEFAULT_KP    = 0.8
MAX_DW        = 0.40   # rad/s clamp
SMOOTH_WINDOW = 15

# ─── ROI (ground plane rows to analyze) ──────────────────────────────────────
ROW_START_FRAC = 0.45
ROW_END_FRAC   = 0.90

MODEL_W, MODEL_H = 640, 320

# ─── EgoLanesLite class ───────────────────────────────────────────────────────

class EgoLanesLite:
    def __init__(self, model_path: str):
        self.sess = ort.InferenceSession(
            model_path,
            providers=["CUDAExecutionProvider", "CPUExecutionProvider"],
        )
        self.mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        self.std  = np.array([0.229, 0.224, 0.225], dtype=np.float32)
        print(f"[EgoLanesLite] {Path(model_path).name}  "
              f"in={self.sess.get_inputs()[0].shape}")

    def infer(self, frame_bgr: np.ndarray) -> np.ndarray:
        img = cv2.resize(frame_bgr, (MODEL_W, MODEL_H))
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        inp = ((img - self.mean) / self.std).transpose(2, 0, 1)[np.newaxis]
        logits = self.sess.run(None, {"input": inp})[0][0]
        return 1.0 / (1.0 + np.exp(-np.clip(logits, -88, 88)))  # (3,H,W)


# ─── Overlay loader ───────────────────────────────────────────────────────────

def load_overlay(overlay_path: str, target_w: int, target_h: int):
    """
    Load bulldog_overlay.png, scale giữ AR, center vào canvas target_w×target_h.

    Returns:
        overlay_bgra : (target_h, target_w, 4) uint8 — để blend lên frame
        right_ref_xs : array shape (target_h,) float32 — x của outer right green edge
                       per row (-1 nếu row đó không có reference)
        left_ref_xs  : array shape (target_h,) float32 — outer left green edge per row
    """
    img = cv2.imread(overlay_path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(f"Overlay not found: {overlay_path}")
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2BGRA)

    src_h, src_w = img.shape[:2]
    scale   = min(target_w / src_w, target_h / src_h)
    sw, sh  = int(src_w * scale), int(src_h * scale)
    resized = cv2.resize(img, (sw, sh), interpolation=cv2.INTER_LINEAR)

    canvas = np.zeros((target_h, target_w, 4), np.uint8)
    ox = (target_w - sw) // 2
    oy = (target_h - sh) // 2
    canvas[oy:oy + sh, ox:ox + sw] = resized
    overlay_bgra = canvas

    # ── Extract inner edges per row ──────────────────────────────────────────
    bgr     = canvas[:, :, :3].copy()
    visible = (canvas[:, :, 3] > 30).astype(np.uint8)
    hsv     = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

    # Red inner boundary
    red1  = cv2.inRange(hsv, np.array([0, 100, 100]),   np.array([10, 255, 255]))
    red2  = cv2.inRange(hsv, np.array([170, 100, 100]), np.array([180, 255, 255]))
    red   = (red1 | red2) & visible
    # Green corridor (fallback khi không có red)
    green = cv2.inRange(hsv, np.array([35, 80, 80]), np.array([85, 255, 255])) & visible

    mid = target_w // 2
    right_ref_xs = np.full(target_h, -1.0, dtype=np.float32)
    left_ref_xs  = np.full(target_h, -1.0, dtype=np.float32)

    xs = np.arange(target_w)
    for r in range(target_h):
        # Right outer edge = rightmost green pixel của right corridor
        gi = np.where((green[r] > 0) & (xs >= mid))[0]
        if len(gi):
            right_ref_xs[r] = float(gi[-1])
        else:
            # Fallback: rightmost red pixel ở bên phải mid
            ri = np.where((red[r] > 0) & (xs >= mid))[0]
            if len(ri):
                right_ref_xs[r] = float(ri[-1])

        # Left outer edge = leftmost green pixel của left corridor
        gl = np.where((green[r] > 0) & (xs < mid))[0]
        if len(gl):
            left_ref_xs[r] = float(gl[0])
        else:
            li = np.where((red[r] > 0) & (xs < mid))[0]
            if len(li):
                left_ref_xs[r] = float(li[0])

    valid = (right_ref_xs >= 0).sum()
    print(f"[Overlay] Loaded {Path(overlay_path).name} → {sw}×{sh} → canvas {target_w}×{target_h}")
    print(f"[Overlay] Right outer ref: {valid}/{target_h} rows valid")
    return overlay_bgra, right_ref_xs, left_ref_xs


# ─── Right mark finder (EgoLanesLite) ────────────────────────────────────────

def find_mark_xs_per_row(probs: np.ndarray, orig_w: int, orig_h: int):
    """
    Trả về dict row_orig → right_x_orig để so sánh với right_ref_xs.
    Chỉ xét vùng ground plane.
    """
    row0 = int(MODEL_H * ROW_START_FRAC)
    row1 = int(MODEL_H * ROW_END_FRAC)
    sx   = orig_w / MODEL_W
    sy   = orig_h / MODEL_H

    right_mask = (probs[CH_RIGHT] > LANE_THRESH)
    left_mask  = (probs[CH_LEFT]  > LANE_THRESH)

    right_map = {}  # orig_row → x_orig
    left_map  = {}
    for r in range(row0, row1):
        orig_r = int(r * sy)
        rc = np.where(right_mask[r])[0]
        lc = np.where(left_mask[r])[0]
        if len(rc) >= 3:
            right_map[orig_r] = float(rc.mean()) * sx
        if len(lc) >= 3:
            left_map[orig_r] = float(lc.mean()) * sx

    return right_map, left_map


# ─── Lateral error from overlay ref ──────────────────────────────────────────

def compute_error_vs_overlay(right_map: dict, right_ref_xs: np.ndarray,
                              orig_w: int, orig_h: int) -> tuple:
    """
    So sánh vạch phải detected với đường đỏ của overlay.
    Lấy trung bình theo các row trong vùng bottom 40% (gần nhất).

    error_px > 0 → vạch phải ở bên PHẢI đường đỏ → robot lệch vào lề → quẹo phải
    error_px < 0 → vạch phải ở bên TRÁI đường đỏ → robot lệch ra xa lề → quẹo trái
    """
    bot_start = int(orig_h * 0.55)
    errors, right_xs, ref_xs = [], [], []

    for r, rx in right_map.items():
        if r < bot_start:
            continue
        if right_ref_xs[r] < 0:
            continue
        ref_x = float(right_ref_xs[r])
        errors.append(rx - ref_x)
        right_xs.append(rx)
        ref_xs.append(ref_x)

    if not errors:
        return 0.0, 0.0, -1.0, -1.0, 0

    error_px   = float(np.median(errors))
    error_norm = float(np.clip(error_px / (orig_w / 4.0), -1.0, 1.0))
    right_x_mean = float(np.mean(right_xs))
    ref_x_mean   = float(np.mean(ref_xs))
    return error_px, error_norm, right_x_mean, ref_x_mean, len(errors)


# ─── Visualizer ───────────────────────────────────────────────────────────────

def draw_hud(frame: np.ndarray,
             probs: np.ndarray,
             overlay_bgra: np.ndarray,
             right_map: dict,
             left_map: dict,
             right_ref_xs: np.ndarray,
             left_ref_xs: np.ndarray,
             error_px: float,
             error_norm: float,
             smoothed_norm: float,
             delta_omega: float,
             n_rows: int,
             fps: float) -> np.ndarray:
    orig_h, orig_w = frame.shape[:2]

    # ── 1. Blend bulldog_overlay lên frame (giống safety video) ──────────────
    if overlay_bgra is not None:
        alpha = overlay_bgra[:, :, 3:4].astype(np.float32) / 255.0
        bgr_o = overlay_bgra[:, :, :3].astype(np.float32)
        frame_f = frame.astype(np.float32)
        frame = np.clip(
            frame_f * (1.0 - alpha * 0.55) + bgr_o * alpha * 0.55, 0, 255
        ).astype(np.uint8)

    # ── 2. EgoLanesLite lane marking overlay (mỏng, semi-transparent) ────────
    right_vis = cv2.resize(
        (probs[CH_RIGHT] > LANE_THRESH).astype(np.uint8) * 255,
        (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)
    left_vis = cv2.resize(
        (probs[CH_LEFT] > LANE_THRESH).astype(np.uint8) * 255,
        (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)
    lm_vis = frame.copy()
    lm_vis[right_vis > 0] = (0, 220, 255)   # vàng = vạch phải
    lm_vis[left_vis  > 0] = (180, 100, 30)  # biru gelap = vạch trái
    frame = cv2.addWeighted(frame, 0.72, lm_vis, 0.28, 0)

    top_y = int(orig_h * ROW_START_FRAC)
    bot_y = int(orig_h * ROW_END_FRAC)

    # ── 3. Vẽ đường tham chiếu = cạnh ngoài phải corridor xanh ─────────────
    pts_ref = []
    for r in range(top_y, bot_y, 3):
        if right_ref_xs[r] >= 0:
            pts_ref.append((int(right_ref_xs[r]), r))
    if len(pts_ref) > 2:
        pts_np = np.array(pts_ref, dtype=np.int32).reshape(-1, 1, 2)
        # Vẽ đường trắng rộng làm nền, rồi xanh lá đậm lên trên
        cv2.polylines(frame, [pts_np], False, (255, 255, 255), 5, cv2.LINE_AA)
        cv2.polylines(frame, [pts_np], False, (0, 220, 60), 3, cv2.LINE_AA)

    # ── 4. Vẽ vạch phải detected trung bình (đường vàng đậm) ─────────────────
    pts_det = []
    for r in sorted(right_map.keys()):
        if top_y <= r <= bot_y:
            pts_det.append((int(right_map[r]), r))
    if len(pts_det) > 2:
        pts_np = np.array(pts_det, dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(frame, [pts_np], False, (0, 200, 255), 2, cv2.LINE_AA)

    # ── 5. HUD panel ─────────────────────────────────────────────────────────
    hud_bg = frame.copy()
    cv2.rectangle(hud_bg, (0, 0), (480, 140), (0, 0, 0), -1)
    frame = cv2.addWeighted(frame, 0.45, hud_bg, 0.55, 0)

    err_abs = abs(smoothed_norm)
    if err_abs < 0.08:
        col = (0, 255, 0);    status = "ON TARGET"
    elif err_abs < 0.25:
        col = (0, 180, 255);  status = "STEER RIGHT" if smoothed_norm > 0 else "STEER LEFT"
    else:
        col = (0, 0, 255);    status = "CORRECT RIGHT" if smoothed_norm > 0 else "CORRECT LEFT"

    cv2.putText(frame, "LATERAL SERVO  [EgoLanesLite + Overlay]",
                (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 2)
    cv2.putText(frame, f"err={smoothed_norm:+.3f}  {status}",
                (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.75, col, 2)
    cv2.putText(frame, f"dw={delta_omega:+.3f} rad/s  err_px={error_px:+.0f}",
                (10, 82), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (200, 200, 255), 1)
    cv2.putText(frame, f"ref_rows={n_rows}  GREEN=outer corridor boundary  YELLOW=detected",
                (10, 104), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (80, 220, 80), 1)
    cv2.putText(frame, f"{fps:.0f}fps  align YELLOW onto GREEN boundary = on lane",
                (10, 124), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (80, 200, 80), 1)

    # ── 6. Error bar ─────────────────────────────────────────────────────────
    bar_y  = orig_h - 28
    bar_x0 = orig_w // 4
    bar_x1 = 3 * orig_w // 4
    bar_cx = orig_w // 2
    cv2.rectangle(frame, (bar_x0, bar_y - 8), (bar_x1, bar_y + 8), (30, 30, 30), -1)
    cv2.line(frame, (bar_cx, bar_y - 12), (bar_cx, bar_y + 12), (200, 200, 200), 1)
    ind_x = int(np.clip(bar_cx + int(smoothed_norm * (bar_x1 - bar_cx)), bar_x0, bar_x1))
    cv2.circle(frame, (ind_x, bar_y), 9, col, -1)
    cv2.putText(frame, "L", (bar_x0 - 16, bar_y + 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)
    cv2.putText(frame, "R", (bar_x1 + 4,  bar_y + 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)

    return frame


# ─── Main processor ───────────────────────────────────────────────────────────

def process(video_path: str, output_path: str, overlay_path: str,
            model_path: str, kp: float, skip: int = 3, max_frames: int = 0):

    model = EgoLanesLite(model_path)

    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        print(f"[ERROR] Cannot open {video_path}"); return

    fps_in  = cap.get(cv2.CAP_PROP_FPS) or 30.0
    orig_w  = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    orig_h  = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total   = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps_out = fps_in / max(skip, 1)

    overlay_bgra, right_ref_xs, left_ref_xs = load_overlay(overlay_path, orig_w, orig_h)

    Path(output_path).parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(output_path,
                             cv2.VideoWriter_fourcc(*"mp4v"),
                             fps_out, (orig_w, orig_h))

    err_hist  = deque(maxlen=SMOOTH_WINDOW)
    fps_win   = deque(maxlen=20)
    rows_csv  = []
    frame_idx = 0

    print(f"\n[Lateral Servo]  {orig_w}x{orig_h} @ {fps_in:.0f}fps  {total} frames")
    print(f"  Kp={kp}  skip={skip}  skip={skip}")
    print(f"  Logic: yellow lane mark (EgoLanesLite) must align with outer green corridor edge")
    print(f"  Output: {output_path}\n")

    while True:
        ret, frame = cap.read()
        if not ret: break
        frame_idx += 1
        if (frame_idx - 1) % max(skip, 1) != 0:
            continue
        if max_frames and frame_idx > max_frames:
            break

        t0  = time.time()
        t_s = (frame_idx - 1) / fps_in

        probs = model.infer(frame)
        right_map, left_map = find_mark_xs_per_row(probs, orig_w, orig_h)

        error_px, error_norm, right_x_mean, ref_x_mean, n_rows = \
            compute_error_vs_overlay(right_map, right_ref_xs, orig_w, orig_h)

        if n_rows == 0:
            error_norm = 0.0   # no detection → no correction

        err_hist.append(error_norm)
        smoothed = float(np.mean(err_hist))

        # error_norm > 0 → vạch vàng SANG PHẢI đường đỏ → quẹo phải
        delta_omega = float(np.clip(kp * smoothed, -MAX_DW, MAX_DW))

        t1 = time.time()
        fps_win.append(1.0 / max(t1 - t0, 1e-4))
        fps_actual = float(np.mean(fps_win))

        viz = draw_hud(
            frame.copy(), probs, overlay_bgra,
            right_map, left_map, right_ref_xs, left_ref_xs,
            error_px, error_norm, smoothed, delta_omega, n_rows, fps_actual,
        )
        writer.write(viz)

        rows_csv.append({
            "frame":       frame_idx,
            "t_s":         round(t_s, 3),
            "right_x":     round(right_x_mean, 1),
            "ref_x":       round(ref_x_mean, 1),
            "error_px":    round(error_px, 1),
            "error_norm":  round(error_norm, 4),
            "smooth_norm": round(smoothed, 4),
            "delta_omega": round(delta_omega, 4),
            "n_rows":      n_rows,
            "inf_ms":      round((t1 - t0) * 1000, 1),
        })

        if frame_idx % 120 == 0:
            pct = frame_idx / total * 100 if total else 0
            print(f"  [{frame_idx}/{total} {pct:.0f}%] "
                  f"right_x={int(right_x_mean):4d}  ref_x={int(ref_x_mean):4d}  "
                  f"err_px={error_px:+.0f}  smooth={smoothed:+.3f}  "
                  f"dw={delta_omega:+.3f}  rows={n_rows}  {fps_actual:.1f}fps")

    cap.release()
    writer.release()

    if rows_csv:
        csv_path = Path(output_path).with_suffix(".csv")
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=rows_csv[0].keys())
            w.writeheader(); w.writerows(rows_csv)
        print(f"\n[CSV] {len(rows_csv)} rows → {csv_path}")

    if rows_csv:
        det_pct  = np.mean([r["n_rows"] > 0 for r in rows_csv]) * 100
        errs     = [r["error_px"] for r in rows_csv if r["n_rows"] > 0]
        omegas   = [abs(r["delta_omega"]) for r in rows_csv]
        print(f"\n{'='*60}")
        print(f"  Lateral Servo Summary — {Path(video_path).parent.name}")
        print(f"{'='*60}")
        print(f"  Frames processed    : {len(rows_csv)}")
        print(f"  Right mark detected : {det_pct:.1f}%")
        if errs:
            print(f"  Error (px) mean     : {np.mean(errs):+.1f}  "
                  f"std={np.std(errs):.1f}  max={max(abs(e) for e in errs):.0f}")
        print(f"  Avg |dw| correction : {np.mean(omegas):.3f} rad/s")
        print(f"{'='*60}")
        print(f"  Output: {output_path}")


# ─── CLI ──────────────────────────────────────────────────────────────────────

def main():
    _root = Path(__file__).resolve().parents[3]
    ap = argparse.ArgumentParser(
        description="Lateral Servo — align EgoLanesLite right mark with overlay inner edge")
    ap.add_argument("--video",   default="results/drive_session_02/camera_front.mp4")
    ap.add_argument("--overlay", default=str(_root / "bulldog_overlay.png"))
    ap.add_argument("--output",  default="results/drive_session_02/lateral_servo.mp4")
    ap.add_argument("--model",   default=str(
        Path.home() / ".cache/autopilot/EgoLanesLite_FP32.onnx"))
    ap.add_argument("--kp",      type=float, default=DEFAULT_KP)
    ap.add_argument("--skip",    type=int,   default=3)
    ap.add_argument("--max-frames", type=int, default=0)
    args = ap.parse_args()

    process(
        video_path  = args.video,
        output_path = args.output,
        overlay_path= args.overlay,
        model_path  = args.model,
        kp          = args.kp,
        skip        = args.skip,
        max_frames  = args.max_frames,
    )

if __name__ == "__main__":
    main()
