# lane_keep_assist_sim

**Dev-only** companion to [`lane_keep_assist`](../lane_keep_assist). Fakes
the SUMTN AI and the lateral servo by replaying canned scenarios onto the
real ROS topics, so the production `lka_fusion_node` runs through its full
guard matrix without a camera attached.

Install only on dev workstations / bring-up boxes. Do **not** ship to
Bulldog04 for normal driving.

---

## Why a separate package?

The pure-Python scenario library and the offline CLI runner live inside
`lane_keep_assist` (they're needed by unit tests and by anyone wanting to
iterate on fusion math). The **ROS fakes** are pure dev tooling, so they
live here to keep the production colcon install lean and to prevent a sim
dependency from creeping into robot `package.xml`.

Depends on `lane_keep_assist` for the scenario generators and the
`servo_status` text format — so build them together.

---

## Build

```bash
cd ~/cargobot_ws
colcon build --packages-select lane_keep_assist lane_keep_assist_sim --symlink-install
source install/setup.bash
```

---

## Run a full-stack sim

```bash
ros2 launch lane_keep_assist_sim lka_sim.launch.py \
    scenario:=straight_right_edge_drift \
    record_csv:=/tmp/lka_fusion_record.csv
```

Scenario names are defined in `lane_keep_assist.scenarios.SCENARIOS`. See
the parent README for the full table.

Emulate a servo crash mid-run:

```bash
ros2 launch lane_keep_assist_sim lka_sim.launch.py \
    scenario:=stale_correction freeze_after:=0.3
```

While the sim runs, open a second terminal and attach the live dashboard:

```bash
ros2 run lane_keep_assist lka_tui_node.py
```

---

## Compare sim vs. pure-Python offline run

```bash
# On-robot sim (CSV from fusion_recorder)
ros2 launch lane_keep_assist_sim lka_sim.launch.py \
    scenario:=straight_right_edge_drift

# Pure-Python reference (CSV from offline_runner in lane_keep_assist)
python3 -m lane_keep_assist.offline_runner --scenario straight_right_edge_drift

diff <(cut -d, -f1,8,9 /tmp/lka_fusion_record.csv) \
     <(cut -d, -f1,8,9 /tmp/lka_offline/straight_right_edge_drift.csv)
```

A clean diff proves the ROS plumbing doesn't perturb the fusion result.

---

## Files

```
lane_keep_assist_sim/
├── CMakeLists.txt
├── package.xml
├── README.md
├── launch/
│   └── lka_sim.launch.py         # fakes + real fusion node + recorder
└── scripts/
    ├── sumtn_publisher_sim.py    # publishes /lane_follow_cmd_raw + /map_status + /lka_enable
    ├── servo_publisher_sim.py    # publishes /lateral_servo_correction + /lateral_servo_status
    └── fusion_recorder.py        # records /lka_fusion_debug into a CSV trace
```
