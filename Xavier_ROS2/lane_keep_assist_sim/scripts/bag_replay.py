#!/usr/bin/env python3
"""
bag_replay.py — replay a rosbag2 (sqlite3) through the LKA pipeline offline.

Reads CompressedImage + Twist from a bag WITHOUT needing a ROS runtime (mini
CDR parser), runs EgoLanesLite on every frame, pipes err_px/confidence plus
the recorded human /cmd_vel (stand-in for SUMTN AI command) through the
shared FusionState engine, and writes:

    - overlay MP4:   frame + lane mask + right-edge ref + err arrow + telemetry
    - trace CSV:     one row per fused tick

This is the verification harness to confirm predictions look sane on Bulldog04
camera data before flipping the correction layer live.

Usage (Mac or Linux, no ROS required):
    python3 bag_replay.py \\
        --bag /path/to/rosbag2_... \\
        --out /path/to/output_dir \\
        --duration 30
"""

from __future__ import annotations

import argparse
import csv
import os
import sqlite3
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Iterator, Optional

import cv2
import numpy as np
import onnxruntime as ort

# ── Import shared LKA library ──────────────────────────────────────────────
_THIS = Path(__file__).resolve()
_PKG_ROOT = _THIS.parents[2]  # Xavier_ROS2/
sys.path.insert(0, str(_PKG_ROOT / "lane_keep_assist"))
from lane_keep_assist.fusion import FusionConfig, FusionState, HIGH_CMD_FWD  # noqa: E402


# ── EgoLanesLite constants (mirror lateral_servo_node.py) ──────────────────
CH_RIGHT = 1
LANE_THRESH = 0.45
MODEL_W, MODEL_H = 640, 320
ROW_START_FRAC = 0.45
ROW_END_FRAC = 0.90
_IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
_IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


# ── Mini CDR parser ────────────────────────────────────────────────────────
# ROS2 CDR (OMG): 4-byte encapsulation header then aligned fields.
# Each field aligns to min(size, 8) relative to start of the body.

class CDRReader:
    def __init__(self, payload: bytes) -> None:
        if len(payload) < 4:
            raise ValueError("payload too short for CDR encap header")
        encap = payload[:2]
        # 00 01 → CDR_LE (little-endian), 00 00 → CDR_BE
        if encap == b"\x00\x01":
            self._end = "<"
        elif encap == b"\x00\x00":
            self._end = ">"
        else:
            raise ValueError(f"unsupported CDR encap: {encap!r}")
        self._buf = payload
        self._p = 4  # start of body

    def _align(self, n: int) -> None:
        # Alignment is relative to the body start (offset 4).
        body_off = self._p - 4
        pad = (-body_off) % n
        self._p += pad

    def u32(self) -> int:
        self._align(4)
        v = struct.unpack_from(self._end + "I", self._buf, self._p)[0]
        self._p += 4
        return v

    def i32(self) -> int:
        self._align(4)
        v = struct.unpack_from(self._end + "i", self._buf, self._p)[0]
        self._p += 4
        return v

    def f64(self) -> float:
        self._align(8)
        v = struct.unpack_from(self._end + "d", self._buf, self._p)[0]
        self._p += 8
        return v

    def string(self) -> str:
        n = self.u32()
        # n includes trailing NUL
        raw = self._buf[self._p:self._p + n - 1]
        self._p += n
        return raw.decode("utf-8", errors="replace")

    def bytes(self, n: int) -> bytes:
        v = self._buf[self._p:self._p + n]
        self._p += n
        return v


def parse_compressed_image(payload: bytes) -> tuple[int, int, str, bytes]:
    r = CDRReader(payload)
    sec = r.i32()
    nsec = r.u32()
    _frame_id = r.string()
    fmt = r.string()
    data_len = r.u32()
    data = r.bytes(data_len)
    return sec, nsec, fmt, data


def parse_twist(payload: bytes) -> tuple[float, float]:
    r = CDRReader(payload)
    _lx = r.f64()
    _ly = r.f64()
    _lz = r.f64()
    _ax = r.f64()
    _ay = r.f64()
    az = r.f64()
    return _lx, az  # linear.x, angular.z


# ── Bag reader ─────────────────────────────────────────────────────────────

@dataclass
class BagTopic:
    topic_id: int
    name: str
    type_: str


def open_bag(db_path: str) -> sqlite3.Connection:
    conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    conn.row_factory = sqlite3.Row
    return conn


def topic_map(conn: sqlite3.Connection) -> dict[str, BagTopic]:
    rows = conn.execute("SELECT id, name, type FROM topics").fetchall()
    return {r["name"]: BagTopic(r["id"], r["name"], r["type"]) for r in rows}


def iter_messages(
    conn: sqlite3.Connection, topic_id: int,
    t_start_ns: Optional[int], t_end_ns: Optional[int],
) -> Iterator[tuple[int, bytes]]:
    q = "SELECT timestamp, data FROM messages WHERE topic_id = ?"
    params: list = [topic_id]
    if t_start_ns is not None:
        q += " AND timestamp >= ?"
        params.append(t_start_ns)
    if t_end_ns is not None:
        q += " AND timestamp < ?"
        params.append(t_end_ns)
    q += " ORDER BY timestamp ASC"
    for row in conn.execute(q, params):
        yield row["timestamp"], row["data"]


# ── EgoLanesLite inference ─────────────────────────────────────────────────

def build_session(model_path: str) -> ort.InferenceSession:
    providers = ["CoreMLExecutionProvider", "CPUExecutionProvider"]
    try:
        return ort.InferenceSession(model_path, providers=providers)
    except Exception:
        return ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])


def infer_probs(sess: ort.InferenceSession, frame_bgr: np.ndarray) -> np.ndarray:
    img = cv2.resize(frame_bgr, (MODEL_W, MODEL_H))
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    inp = ((img - _IMAGENET_MEAN) / _IMAGENET_STD).transpose(2, 0, 1)[np.newaxis]
    logits = sess.run(None, {"input": inp})[0][0]
    return 1.0 / (1.0 + np.exp(-np.clip(logits, -88, 88)))


def load_overlay(overlay_path: str, target_w: int, target_h: int,
                 shift_x: int = 0) -> tuple[np.ndarray, np.ndarray]:
    """Return (right_ref_xs, canvas_bgra) sized to (target_h, target_w).

    shift_x is a debug knob (px) — overlay PNG is already calibrated for the
    target camera; shift should stay 0 in production.
    """
    img = cv2.imread(overlay_path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(overlay_path)
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2BGRA)
    src_h, src_w = img.shape[:2]
    scale = min(target_w / src_w, target_h / src_h)
    sw, sh = int(src_w * scale), int(src_h * scale)
    canvas = np.zeros((target_h, target_w, 4), np.uint8)
    ox = (target_w - sw) // 2 + int(shift_x)
    resized = cv2.resize(img, (sw, sh), cv2.INTER_LINEAR)
    x0 = max(0, ox)
    x1 = min(target_w, ox + sw)
    if x1 > x0:
        canvas[0:sh, x0:x1] = resized[:, x0 - ox:x0 - ox + (x1 - x0)]

    bgr = canvas[:, :, :3]
    visible = (canvas[:, :, 3] > 30).astype(np.uint8)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, np.array([35, 80, 80]), np.array([85, 255, 255])) & visible

    mid = target_w // 2
    right_ref_xs = np.full(target_h, -1.0, dtype=np.float32)
    xs = np.arange(target_w)
    for r in range(target_h):
        gi = np.where((green[r] > 0) & (xs >= mid))[0]
        if len(gi):
            right_ref_xs[r] = float(gi[-1])
    return right_ref_xs, canvas


def blend_overlay(frame_bgr: np.ndarray, canvas_bgra: np.ndarray,
                  alpha_scale: float = 1.0) -> np.ndarray:
    """Alpha-composite BGRA canvas onto BGR frame (in-place safe: returns new)."""
    out = frame_bgr.copy()
    alpha = (canvas_bgra[:, :, 3].astype(np.float32) / 255.0) * float(alpha_scale)
    alpha = np.clip(alpha, 0.0, 1.0)[:, :, None]
    fg = canvas_bgra[:, :, :3].astype(np.float32)
    bg = out.astype(np.float32)
    out = (fg * alpha + bg * (1.0 - alpha)).astype(np.uint8)
    return out


def _scannable_rows(right_ref_xs: np.ndarray, orig_w: int, orig_h: int) -> int:
    """Rows in [row0, row1) that survive bot_start + ref-exists filters.
    Mirrors servo_status.DEFAULT_TARGET_ROWS (=109 for Bulldog05 720p). Must be
    computed per-resolution; for Bulldog04 360p the value is typically ~108."""
    row0 = int(MODEL_H * ROW_START_FRAC)
    row1 = int(MODEL_H * ROW_END_FRAC)
    sy = orig_h / MODEL_H
    bot_start = int(orig_h * 0.55)
    n = 0
    for r in range(row0, row1):
        orig_r = int(r * sy)
        if orig_r < bot_start:
            continue
        if right_ref_xs[orig_r] < 0:
            continue
        n += 1
    return n


def compute_error(probs: np.ndarray, right_ref_xs: np.ndarray,
                  orig_w: int, orig_h: int,
                  target_rows: int) -> tuple[float, float, int, float]:
    row0 = int(MODEL_H * ROW_START_FRAC)
    row1 = int(MODEL_H * ROW_END_FRAC)
    sx, sy = orig_w / MODEL_W, orig_h / MODEL_H
    bot_start = int(orig_h * 0.55)

    right_mask = (probs[CH_RIGHT] > LANE_THRESH)
    errors = []
    for r in range(row0, row1):
        rc = np.where(right_mask[r])[0]
        if len(rc) < 3:
            continue
        orig_r = int(r * sy)
        if orig_r < bot_start:
            continue
        if right_ref_xs[orig_r] < 0:
            continue
        rx = float(rc.mean()) * sx
        errors.append(rx - float(right_ref_xs[orig_r]))

    n = len(errors)
    confidence = float(n) / max(1, target_rows)
    confidence = min(1.0, confidence)
    if not errors:
        return 0.0, 0.0, 0, 0.0
    err_px = float(np.median(errors))
    err_norm = float(np.clip(err_px / (orig_w / 4.0), -1.0, 1.0))
    return err_px, err_norm, n, confidence


# ── Overlay rendering ──────────────────────────────────────────────────────

def draw_overlay(frame: np.ndarray, probs: np.ndarray,
                 right_ref_xs: np.ndarray,
                 overlay_canvas: np.ndarray,
                 telemetry: dict) -> np.ndarray:
    h, w = frame.shape[:2]

    # 1) Composite full bulldog_overlay.png on camera frame (alpha from PNG)
    out = blend_overlay(frame, overlay_canvas, alpha_scale=0.55)

    # 2) Right-lane probability → red tint
    right_prob = cv2.resize(probs[CH_RIGHT], (w, h))
    right_mask = (right_prob > LANE_THRESH).astype(np.uint8) * 255
    color = np.zeros_like(out)
    color[:, :, 2] = right_mask  # red channel
    out = cv2.addWeighted(out, 1.0, color, 0.35, 0)

    # 3) Left-lane probability (channel 0) → blue tint (for context)
    left_prob = cv2.resize(probs[0], (w, h))
    left_mask = (left_prob > LANE_THRESH).astype(np.uint8) * 255
    color2 = np.zeros_like(out)
    color2[:, :, 0] = left_mask  # blue
    out = cv2.addWeighted(out, 1.0, color2, 0.25, 0)

    # Err arrow (from centre of bottom band)
    y_arrow = int(h * 0.80)
    x_ref_at = None
    # mean ref x near the arrow row
    refs = right_ref_xs[max(0, y_arrow - 5):min(h, y_arrow + 5)]
    refs = refs[refs > 0]
    if len(refs):
        x_ref_at = int(refs.mean())
        cv2.circle(out, (x_ref_at, y_arrow), 6, (0, 255, 0), 2)
        err_px = telemetry["err_px"]
        tip = (int(x_ref_at + err_px), y_arrow)
        cv2.arrowedLine(out, (x_ref_at, y_arrow), tip,
                        (0, 0, 255), 2, tipLength=0.2)

    # Telemetry HUD
    lines = [
        f"t={telemetry['t']:6.2f}s  frame={telemetry['frame']:4d}",
        f"err_px = {telemetry['err_px']:+7.1f}  conf = {telemetry['conf']:.2f}  rows={telemetry['rows']:3d}",
        f"AI_az  = {telemetry['ai_az']:+.3f}  corr_raw = {telemetry['corr_raw']:+.3f}",
        f"ema    = {telemetry['ema']:+.3f}  offset   = {telemetry['offset']:+.3f}",
        f"out_az = {telemetry['out_az']:+.3f}  mask = {telemetry['mask']}",
    ]
    y = 22
    for ln in lines:
        cv2.putText(out, ln, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, ln, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)
        y += 22
    return out


# ── Main ───────────────────────────────────────────────────────────────────

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True, help="rosbag2 directory (contains metadata.yaml + *.db3)")
    ap.add_argument("--out", required=True, help="output directory")
    ap.add_argument("--duration", type=float, default=30.0, help="seconds to replay (from bag start)")
    ap.add_argument("--offset", type=float, default=0.0, help="start offset seconds into bag")
    ap.add_argument("--model",
                    default=str(Path.home() / ".cache/autopilot/EgoLanesLite_FP32.onnx"))
    ap.add_argument("--overlay", default=str(_PKG_ROOT.parent / "bulldog_overlay.png"))
    ap.add_argument("--overlay-shift-x", type=int, default=0,
                    help="Horizontal pixel shift of the overlay (per-robot calibration).")
    ap.add_argument("--image-topic", default="/camera_front/camera/image_raw/compressed")
    ap.add_argument("--twist-topic", default="/cmd_vel")
    ap.add_argument("--fps", type=float, default=15.0, help="output video fps")
    ap.add_argument("--max-frames", type=int, default=0, help="cap frames processed (0 = unlimited)")
    args = ap.parse_args()

    bag_dir = Path(args.bag)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    # Find the .db3
    db3s = sorted(bag_dir.glob("*.db3"))
    if not db3s:
        print(f"[ERR] no .db3 found in {bag_dir}", file=sys.stderr)
        return 1

    conn = open_bag(str(db3s[0]))
    topics = topic_map(conn)
    if args.image_topic not in topics:
        print(f"[ERR] image topic {args.image_topic!r} not in bag. Present: {list(topics)}",
              file=sys.stderr)
        return 1
    if args.twist_topic not in topics:
        print(f"[ERR] twist topic {args.twist_topic!r} not in bag. Present: {list(topics)}",
              file=sys.stderr)
        return 1

    # Bag time range
    t_min = conn.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0]
    t_max = conn.execute("SELECT MAX(timestamp) FROM messages").fetchone()[0]
    print(f"[bag] duration {(t_max - t_min)/1e9:.1f}s  "
          f"image_msgs on {args.image_topic}")

    t_start = t_min + int(args.offset * 1e9)
    t_end = t_start + int(args.duration * 1e9)

    # ── Build a twist lookup (sorted timestamps + az array) for nearest-search
    tw_rows = list(iter_messages(conn, topics[args.twist_topic].topic_id,
                                 t_min, t_max))  # use full range for nearest
    tw_ts = np.array([r[0] for r in tw_rows], dtype=np.int64)
    tw_lx = np.empty(len(tw_rows), dtype=np.float64)
    tw_az = np.empty(len(tw_rows), dtype=np.float64)
    for i, (_, payload) in enumerate(tw_rows):
        lx, az = parse_twist(payload)
        tw_lx[i] = lx
        tw_az[i] = az
    print(f"[bag] {len(tw_rows)} twist msgs; az stats "
          f"min={tw_az.min():+.3f}  max={tw_az.max():+.3f}  "
          f"std={tw_az.std():.3f}")

    def twist_at(ts_ns: int) -> tuple[float, float]:
        if len(tw_ts) == 0:
            return 0.0, 0.0
        i = int(np.searchsorted(tw_ts, ts_ns))
        if i == 0:
            j = 0
        elif i >= len(tw_ts):
            j = len(tw_ts) - 1
        else:
            j = i if abs(tw_ts[i] - ts_ns) < abs(tw_ts[i - 1] - ts_ns) else i - 1
        return float(tw_lx[j]), float(tw_az[j])

    # ── Load model + overlay (overlay sized to first frame)
    print(f"[init] loading model: {args.model}")
    sess = build_session(args.model)
    input_name = sess.get_inputs()[0].name
    # override constants if model expects a different input name
    if input_name != "input":
        # rebuild infer with correct name
        def _infer(frame):  # noqa: E306
            img = cv2.resize(frame, (MODEL_W, MODEL_H))
            img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
            inp = ((img - _IMAGENET_MEAN) / _IMAGENET_STD).transpose(2, 0, 1)[np.newaxis]
            logits = sess.run(None, {input_name: inp})[0][0]
            return 1.0 / (1.0 + np.exp(-np.clip(logits, -88, 88)))
        infer_fn = _infer
    else:
        infer_fn = lambda f: infer_probs(sess, f)

    # ── FusionState
    cfg = FusionConfig()
    state = FusionState(cfg, enable_lka=True)
    state.set_high_cmd(HIGH_CMD_FWD)

    # ── Writers
    video_path = out_dir / "lka_replay_overlay.mp4"
    csv_path = out_dir / "lka_replay_trace.csv"
    csv_f = open(csv_path, "w", newline="")
    csv_w = csv.writer(csv_f)
    csv_w.writerow([
        "t_rel_s", "frame", "err_px", "err_norm", "rows", "conf",
        "human_lx", "human_az", "corr_raw", "ema_corr", "offset",
        "out_az", "mask_reason",
    ])

    video_writer: Optional[cv2.VideoWriter] = None
    right_ref_xs: Optional[np.ndarray] = None
    overlay_canvas: Optional[np.ndarray] = None
    target_rows: int = 109
    n_proc = 0
    frames_drawn = 0

    img_iter = iter_messages(conn, topics[args.image_topic].topic_id, t_start, t_end)
    for ts_ns, payload in img_iter:
        if args.max_frames and n_proc >= args.max_frames:
            break
        try:
            sec, nsec, fmt, data = parse_compressed_image(payload)
        except Exception as e:
            print(f"[warn] CDR parse failed @ ts={ts_ns}: {e}", file=sys.stderr)
            continue
        arr = np.frombuffer(data, dtype=np.uint8)
        frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is None:
            continue
        h, w = frame.shape[:2]
        if right_ref_xs is None:
            right_ref_xs, overlay_canvas = load_overlay(
                args.overlay, w, h, shift_x=args.overlay_shift_x)
            target_rows = _scannable_rows(right_ref_xs, w, h)
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            video_writer = cv2.VideoWriter(str(video_path), fourcc, args.fps, (w, h))
            print(f"[init] frame {w}x{h}; overlay valid rows = "
                  f"{int((right_ref_xs >= 0).sum())}/{h}; "
                  f"scannable target_rows = {target_rows} "
                  f"(servo_status default {109})")

        probs = infer_fn(frame)
        err_px, err_norm, rows, conf = compute_error(
            probs, right_ref_xs, w, h, target_rows)

        # Feed fusion: treat recorded /cmd_vel as the "AI" command (stand-in
        # for SUMTN during replay). The correction layer adds on top.
        now = ts_ns * 1e-9
        lx, az = twist_at(ts_ns)
        state.set_ai(az, lx, now)

        # Convert EgoLanes err_norm into the raw servo correction input
        # (scale matches lateral_servo_node's P-controller: corr_raw = kp * err_norm).
        # In the live setup kp lives inside lateral_servo; here we pick kp=0.5
        # (the value in lka_params.yaml). Deadband/confidence guards still run.
        KP_SERVO = 0.5
        corr_raw = KP_SERVO * err_norm
        state.set_correction(corr_raw, now)
        state.set_servo_status(err_px=err_px, confidence=conf)

        result = state.step(now)
        if result is None:
            continue

        t_rel = (ts_ns - t_start) * 1e-9
        csv_w.writerow([
            f"{t_rel:.3f}", n_proc, f"{err_px:.2f}", f"{err_norm:.4f}",
            rows, f"{conf:.3f}", f"{lx:.3f}", f"{az:.4f}",
            f"{corr_raw:.4f}", f"{result.ema_corr:.4f}", f"{result.offset:.4f}",
            f"{result.angular_out:.4f}", result.mask_reason.value,
        ])

        overlay = draw_overlay(frame, probs, right_ref_xs, overlay_canvas, {
            "t": t_rel, "frame": n_proc, "err_px": err_px, "conf": conf,
            "rows": rows, "ai_az": az, "corr_raw": corr_raw,
            "ema": result.ema_corr, "offset": result.offset,
            "out_az": result.angular_out, "mask": result.mask_reason.value,
        })
        video_writer.write(overlay)
        frames_drawn += 1
        n_proc += 1

        if n_proc % 30 == 0:
            print(f"  t={t_rel:5.2f}s  f={n_proc:4d}  "
                  f"err={err_px:+7.1f}  conf={conf:.2f}  "
                  f"ai={az:+.3f}  offset={result.offset:+.3f}  "
                  f"mask={result.mask_reason.value}")

    csv_f.close()
    if video_writer is not None:
        video_writer.release()
    conn.close()

    # Summary
    print("")
    print(f"[done] frames processed = {n_proc}")
    print(f"[done] video            = {video_path}")
    print(f"[done] trace            = {csv_path}")
    print(f"[counters] corrections  = {state.counters.corrections}")
    print(f"[counters] masks        = {state.counters.masked}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
