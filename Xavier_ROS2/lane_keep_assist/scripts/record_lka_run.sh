#!/usr/bin/env bash
# record_lka_run.sh — Record ONE closed-loop LKA run for offline analysis.
#
# Captures every topic needed to reconstruct the run: servo internal state,
# the Twist the servo published, the LaneFollowing msg that fed motion_control,
# the final /cmd_vel the robot actually executed, and the annotated debug image
# (already JPEG-compressed, ~5 Hz).
#
# Output layout:
#   ~/lka_bags/<tag>_<YYYYMMDD_HHMMSS>/
#     metadata.yaml
#     <tag>_<stamp>_0.db3       # sqlite3 bag (directly readable by extract_lka_debug.py)
#     params_snapshot.txt       # dump of lateral_servo_node params at record start
#     system_info.txt           # overlay md5 + git head + disk + uptime
#
# Usage (inside bulldog01_ros2 Docker container, after lateral_servo is running):
#
#   # Default: tag="run", unlimited duration (Ctrl-C to stop)
#   ros2 run lane_keep_assist record_lka_run.sh
#
#   # Named run
#   ros2 run lane_keep_assist record_lka_run.sh straight_30m
#
#   # Time-limited (seconds) — auto-stops with clean SIGINT → valid metadata.yaml
#   DUR=60 ros2 run lane_keep_assist record_lka_run.sh curve_left
#
#   # Opt-in: also record raw camera topic /ai/camera/front/bgr (VERY heavy —
#   # only enable for short detection post-mortem).
#   RAW_CAM=1 DUR=15 ros2 run lane_keep_assist record_lka_run.sh raw_probe
#
#   # Fallback if the package hasn't been rebuilt since this script was added:
#   bash /bulldog01_ros2_ws/src/lane_keep_assist/scripts/record_lka_run.sh <tag>
#
# Pulling the bag back to a workstation (run ON the workstation):
#
#   rsync -av --progress \\
#     bulldog04_ros2:~/lka_bags/<run_dir>/ ./lka_bags/<run_dir>/
#
# Offline extract (frames + status strings) using the existing helper:
#
#   python3 /tmp/extract_lka_debug.py ./lka_bags/<run_dir>/ ./lka_bags/<run_dir>/_out
#
# Size envelope: ~9 MB/min with debug image at 5 Hz JPEG q70. A 5-min run is
# ~45 MB — trivial to rsync over the VPN tunnel.

set -euo pipefail

TAG="${1:-${TAG:-run}}"
STAMP="$(date +%Y%m%d_%H%M%S)"
BASE_DIR="${LKA_BAG_DIR:-${HOME}/lka_bags}"
OUT_DIR="${BASE_DIR}/${TAG}_${STAMP}"
DUR="${DUR:-0}"          # 0 = until Ctrl-C
RAW_CAM="${RAW_CAM:-0}"  # 1 = also record /ai/camera/front/bgr

CORE_TOPICS=(
  /lateral_servo_status                     # std_msgs/String — per-frame servo state
  /lateral_servo_cmd                        # geometry_msgs/Twist — controller output
  /lateral_servo_correction                 # geometry_msgs/Twist — fusion input
  /lane_follow_cmd                          # cargobot_msgs/LaneFollowing — seen by motion_control
  /cmd_vel                                  # geometry_msgs/Twist — actuator input
  /lateral_servo_debug_image/compressed     # sensor_msgs/CompressedImage — already JPEG
  /lka_fusion_debug                         # std_msgs/String — if fusion is running
  /lka_fusion_state                         # std_msgs/String — if fusion is running
  /operation_mode                           # std_msgs/UInt8 — AI / Manual / Emergency gating
  /high_level_cmd                           # cargobot_msgs/HighLevelCmd — FWD / TURN / etc.
)

[[ "$RAW_CAM" == "1" ]] && CORE_TOPICS+=( /ai/camera/front/bgr )

# ── Filter to topics that are actually being published right now ────────────
# Avoids `ros2 bag record` waiting forever on a topic that nobody publishes.
AVAIL="$(ros2 topic list 2>/dev/null || true)"
REC_TOPICS=()
SKIPPED=()
for t in "${CORE_TOPICS[@]}"; do
  if grep -qxF "$t" <<<"$AVAIL"; then
    REC_TOPICS+=("$t")
  else
    SKIPPED+=("$t")
  fi
done

if [[ ${#REC_TOPICS[@]} -eq 0 ]]; then
  echo "ERROR: None of the target topics are currently published." >&2
  echo "       Is lateral_servo_node running? ros2 topic list | grep servo" >&2
  exit 1
fi

# ros2 bag record refuses to start if the output folder already exists, so we
# can't pre-create it to drop snapshots in. Instead, stage snapshots in a temp
# dir and copy them into OUT_DIR after rosbag has created it (via EXIT trap so
# it works for both timed and Ctrl-C exits).
mkdir -p "$BASE_DIR"
TMP_META="$(mktemp -d -t lka_rec_meta.XXXXXX)"
finish() {
  if [[ -d "$OUT_DIR" ]]; then
    cp -n "$TMP_META"/*.txt "$OUT_DIR/" 2>/dev/null || true
  fi
  rm -rf "$TMP_META"
}
trap finish EXIT

{
  echo "# lateral_servo_node params @ $(date -Is)"
  ros2 param dump /lateral_servo_node 2>/dev/null || echo "(node not reachable for param dump)"
  echo ""
  echo "# lka_fusion_node params"
  ros2 param dump /lka_fusion_node 2>/dev/null || echo "(not running)"
} > "$TMP_META/params_snapshot.txt"

{
  echo "host:    $(hostname)"
  echo "uname:   $(uname -a)"
  echo "uptime:  $(uptime -p 2>/dev/null || uptime)"
  echo "disk:   "; df -h "$BASE_DIR" | tail -1
  OVERLAY="/bulldog01_ros2_ws/install/lane_keep_assist/share/lane_keep_assist/bulldog_overlay.png"
  [[ -f "$OVERLAY" ]] && echo "overlay_md5: $(md5sum "$OVERLAY" | awk '{print $1}')  ($OVERLAY)"
  SRC="/bulldog01_ros2_ws/src/lane_keep_assist"
  if [[ -d "$SRC/.git" ]]; then
    echo "git_head: $(git -C "$SRC" rev-parse --short HEAD 2>/dev/null)"
    echo "git_dirty:$(git -C "$SRC" status --porcelain 2>/dev/null | wc -l) files"
  fi
} > "$TMP_META/system_info.txt"

# ── Record ──────────────────────────────────────────────────────────────────
echo "[rec] out   : $OUT_DIR"
echo "[rec] topics: ${REC_TOPICS[*]}"
[[ ${#SKIPPED[@]} -gt 0 ]] && echo "[rec] skip  : ${SKIPPED[*]}"
[[ "$DUR" -gt 0 ]] && echo "[rec] dur   : ${DUR}s (auto-stop)"
echo ""

BAG_CMD=( ros2 bag record
  --output "$OUT_DIR"
  --storage sqlite3
  "${REC_TOPICS[@]}" )

if [[ "$DUR" -gt 0 ]]; then
  # SIGINT lets rosbag2 flush metadata.yaml cleanly. SIGTERM would corrupt.
  timeout -s INT "${DUR}" "${BAG_CMD[@]}" || true
else
  "${BAG_CMD[@]}"
fi

echo ""
echo "[done] $OUT_DIR"
du -sh "$OUT_DIR" 2>/dev/null || true
