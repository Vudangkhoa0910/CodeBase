# lane_keep_assist

Lane Keep Assist (LKA) — **correction-only offset layer** fused on top of the
SUMTN behaviour-cloning AI. The servo never replaces the AI; it only adds a
bounded right-edge nudge so the robot tracks the right lane boundary on
straight segments.

Target platform: Bulldog04 (Xavier NX, ROS 2 Humble).

---

## 1. Architecture

```
                         ┌────────────────────────────────────┐
 RTSP cam ──► SUMTN AI ──┤ /lane_follow_cmd_raw  (remapped)   │
                         └──────────────┬─────────────────────┘
                                        │
 RTSP cam ──► lateral_servo_node ──► /lateral_servo_correction
              (EgoLanesLite +             (±0.15 rad/s bounded)
               overlay)                        │
                                        ┌──────┴──────┐
                                        │ lka_fusion  │──► /lane_follow_cmd  (FINAL)
                                        └─────────────┘
                         /map_status ─────┘           │
                         /lka_enable  ────────────────┘  (Bool kill-switch)
```

Five guards protect SUMTN from servo conflict:

| Guard                  | Default | Effect                                                     |
|------------------------|--------:|------------------------------------------------------------|
| `max_correction`       |   0.15  | Hard clip on correction (rad/s)                            |
| `deadband_err_px`      |    80   | Muted when lane-center error is small                      |
| `confidence_threshold` |   0.60  | Muted when EgoLanesLite detects too few rows               |
| high_cmd mask          |  FWD-only | Muted on LEFT(2)/RIGHT(1) — upstream planner owns lateral |
| `correction_ema`       |   0.12  | EMA smoothing; `slew_rate=2 rad/s²` on fused output        |

Baseline tuned on fusion demo v4 (2026-02-10, `corr(CTE, human) = −0.758`).
Do **not** raise `max_correction` above `0.20` without re-validation.

---

## 2. Build on Bulldog04

```bash
# From workstation (this machine): sync sources to robot
rsync -avh --delete \
  Xavier_ROS2/lane_keep_assist \
  bulldog04:~/cargobot_ws/src/

# On the robot
ssh bulldog04
cd ~/cargobot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select lane_keep_assist --symlink-install
source install/setup.bash
```

Prerequisites that must already be on the robot:

- `behaviour_cloning_ros2` built (SUMTN AI node + model weights).
- `cargobot_msgs` built (`LaneFollowing.msg`).
- `~/.cache/autopilot/EgoLanesLite_FP32.onnx` present (pulled earlier).
- ONNX Runtime w/ CUDA installed system-wide (not apt-managed).

---

## 3. Launch

### 3.1 All-in-one (recommended for Bulldog04)

```bash
ros2 launch lane_keep_assist lka_with_ai.launch.py
```

This starts SUMTN AI (with `/lane_follow_cmd` remapped to
`/lane_follow_cmd_raw`), the lateral servo, and the fusion node — everything
needed for LKA-enabled driving.

Override params on the command line if needed:

```bash
ros2 launch lane_keep_assist lka_with_ai.launch.py \
    enable_lka:=true \
    debug_print:=true \
    params_file:=/abs/path/to/custom.yaml
```

### 3.2 Standalone (SUMTN launched elsewhere)

If SUMTN is already running from a parent launch, remap there and just boot
the LKA pieces:

```bash
ros2 launch lane_keep_assist lka_standalone.launch.py
```

The parent launch must contain the remap, e.g.:

```python
SetRemap(src="/lane_follow_cmd", dst="/lane_follow_cmd_raw"),
```

---

## 4. Runtime controls

```bash
# Kill-switch: correction goes to 0, SUMTN passes through untouched
ros2 topic pub -1 /lka_enable std_msgs/msg/Bool '{data: false}'

# Re-enable
ros2 topic pub -1 /lka_enable std_msgs/msg/Bool '{data: true}'

# Inspect fusion math — human-readable, 2 Hz
ros2 topic echo /lka_fusion_debug

# Structured snapshot — 30 Hz, Float32MultiArray (layout: lane_keep_assist/wire.py)
ros2 topic echo /lka_fusion_state

# Live terminal dashboard (low-overhead, SSH-friendly)
ros2 run lane_keep_assist lka_tui_node.py

# Plot any single field live (index from wire.FIELDS)
ros2 run rqt_plot rqt_plot /lka_fusion_state/data[4]    # offset
ros2 run rqt_plot rqt_plot /lka_fusion_state/data[5]    # angular_out

# Watch the final fused command the low-level controller receives
ros2 topic echo /lane_follow_cmd

# Watch only the raw AI command (pre-fusion)
ros2 topic echo /lane_follow_cmd_raw
```

### 4.1 Live debug dashboard (`lka_tui_node`)

Renders one full-screen view of the fusion state in a terminal. Subscribes
to `/lka_fusion_state` and redraws at 10 Hz (configurable via `refresh_hz`).
Zero extra Python deps, ANSI-only — works over SSH without a GUI session.
Shows: current mask reason, AI command, raw correction, EMA, clipped
offset, fused output, `err_px` bar (with deadband line), confidence bar
(with threshold), and a rolling 5-second mask histogram. Use this while
driving to see exactly *when* and *why* the servo is muted.

---

## 5. Development & simulation workflow

All fusion logic lives in the pure-Python library `lane_keep_assist/` — no
ROS runtime needed to iterate on it. Guard behaviour is locked in by
scenario-driven tests.

### 5.1 Unit + scenario tests (fast, no ROS)

```bash
cd Xavier_ROS2/lane_keep_assist
python3 -m pytest test/ -v
```

Expect 51 tests: `test_fusion.py` (guard-by-guard), `test_servo_status.py`
(string parser), `test_scenarios.py` (end-to-end trajectory shape),
`test_wire.py` (Float32MultiArray layout contract).

To replay a single scenario and inspect the CSV trace:

```bash
python3 -m lane_keep_assist.offline_runner --scenario straight_right_edge_drift
# writes /tmp/lka_offline/straight_right_edge_drift.csv
```

Available scenarios (see `lane_keep_assist/scenarios.py`):

| Scenario                      | Validates                                         |
|-------------------------------|---------------------------------------------------|
| `straight_right_edge_drift`   | happy path — small bounded correction applied    |
| `deadband_mute`               | |err_px|<80 → offset==0                          |
| `low_confidence_mute`         | confidence<0.6 → MaskReason.LOW_CONFIDENCE       |
| `turn_command_mute`           | high_cmd≠FWD → MaskReason.HIGH_CMD               |
| `kill_switch_mute`            | lka_enable=false → MaskReason.DISABLED           |
| `stale_correction`            | servo goes silent → MaskReason.STALE after 0.5s  |
| `mask_then_recover`           | re-enable without discontinuity (slew-bounded)   |
| `clip_saturation`             | large corr_raw saturates exactly at 0.15         |

### 5.2 On-robot simulation (exercises the real ROS graph)

Same scenarios, but published onto the real ROS topics and consumed by the
production `lka_fusion_node.py`. Lives in the sibling **`lane_keep_assist_sim`**
package so production installs stay lean — see its README for details.
Quick invocation:

```bash
source install/setup.bash
ros2 launch lane_keep_assist_sim lka_sim.launch.py \
    scenario:=straight_right_edge_drift
```

### 5.3 Adding a new scenario

1. Append a generator to `lane_keep_assist/scenarios.py` and register it in
   `SCENARIOS`.
2. Add a `test_*` assertion in `test/test_scenarios.py` pinning the expected
   guard behaviour.
3. Re-run `python3 -m pytest test/test_scenarios.py -v` until green.
4. Optional: run it through `lka_sim.launch.py` on the robot.

---

## 6. Deployment bring-up checklist (Bulldog04)

1. **Sanity check topics** before starting motion control.
   ```bash
   ros2 topic hz /lane_follow_cmd_raw       # expect ~30 Hz (SUMTN)
   ros2 topic hz /lateral_servo_correction  # expect ~15 Hz (servo)
   ros2 topic hz /lane_follow_cmd           # expect ~30 Hz (fusion)
   ```
2. **Quarantine test**: put robot on blocks, drive via teleop to confirm
   fusion stays centered on straight corridors and clamps on curves.
3. **Slow-drive live test**: `linear_speed: 0.3`, `enable_lka: true`,
   one person on the e-stop. Observe `/lka_fusion_debug` for
   `masked=false` during straight sections and `masked=true` on turns.
4. **Full speed**: only after (2) and (3) log clean for 10+ minutes.

---

## 7. Files

```
lane_keep_assist/                    # ← production package (ships to robot)
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── lka_params.yaml              # tuning knobs (single source of truth)
├── lane_keep_assist/                # pure-Python library (installed)
│   ├── fusion.py                    # FusionState + FusionConfig + MaskReason
│   ├── servo_status.py              # /lateral_servo_status parser
│   ├── scenarios.py                 # scenario generators (shared by sim + tests)
│   ├── offline_runner.py            # pure-Python scenario driver + CLI
│   └── wire.py                      # /lka_fusion_state Float32MultiArray layout
├── launch/
│   ├── lka_standalone.launch.py     # servo + fusion only
│   └── lka_with_ai.launch.py        # SUMTN + servo + fusion  ← deploy
├── scripts/                         # ROS 2 node entry points
│   ├── lateral_servo_node.py        # EgoLanesLite overlay → /lateral_servo_correction
│   ├── lka_fusion_node.py           # SUMTN raw + correction → /lane_follow_cmd
│   └── lka_tui_node.py              # live terminal dashboard for /lka_fusion_state
└── test/
    ├── test_fusion.py               # guard-by-guard unit tests
    ├── test_servo_status.py         # parser unit tests
    ├── test_scenarios.py            # end-to-end trajectory-shape tests
    └── test_wire.py                 # wire-format layout contract

lane_keep_assist_sim/                # ← dev-only companion package
├── CMakeLists.txt
├── package.xml
├── launch/lka_sim.launch.py         # full-stack scenario replay (no camera)
└── scripts/
    ├── sumtn_publisher_sim.py       # ROS fake SUMTN
    ├── servo_publisher_sim.py       # ROS fake servo (+ crash emulation)
    └── fusion_recorder.py           # ROS CSV recorder for on-robot sim
```

Offline validators (`lateral_servo_offline.py`, `lateral_servo_v2_offline.py`)
stay in the `safety` package — they are dev tooling, not deployed on robot.
