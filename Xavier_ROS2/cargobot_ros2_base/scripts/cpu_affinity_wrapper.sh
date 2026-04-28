#!/bin/bash
# =============================================================================
# CPU Affinity Wrapper for Embedded & Middleware ROS2 Nodes
# =============================================================================
# Sử dụng trong launch file để pin embedded nodes vào cores 0-1
# và middleware nodes vào cores 2-3.
#
# Usage (trong launch file — prefix_command):
#   taskset -c 0,1 ros2 run imu_tl720d imu_tl720d_node   (embedded)
#   taskset -c 2,3 ros2 run sensor_fusion ekf_node         (middleware)
#
# Hoặc chạy script này:
#   ./cpu_affinity_wrapper.sh embedded <command>
#   ./cpu_affinity_wrapper.sh middleware <command>
# =============================================================================

TOTAL_CORES=$(nproc)

# Core assignments matching resource_manager.py
if [ "$TOTAL_CORES" -ge 8 ]; then
    EMBEDDED_CORES="0,1"
    MIDDLEWARE_CORES="2,3"
    AI_CORES="4,5,6,7"
elif [ "$TOTAL_CORES" -ge 6 ]; then
    EMBEDDED_CORES="0,1"
    MIDDLEWARE_CORES="2,3"
    AI_CORES="4,5"
else
    # 4 cores or less — no isolation
    EMBEDDED_CORES="0-$((TOTAL_CORES-1))"
    MIDDLEWARE_CORES="0-$((TOTAL_CORES-1))"
    AI_CORES="0-$((TOTAL_CORES-1))"
fi

ROLE="${1:-embedded}"
shift

case "$ROLE" in
    embedded|emb)
        exec taskset -c "$EMBEDDED_CORES" "$@"
        ;;
    middleware|mw)
        exec taskset -c "$MIDDLEWARE_CORES" "$@"
        ;;
    ai)
        exec taskset -c "$AI_CORES" "$@"
        ;;
    *)
        echo "Usage: $0 {embedded|middleware|ai} <command>"
        exit 1
        ;;
esac
