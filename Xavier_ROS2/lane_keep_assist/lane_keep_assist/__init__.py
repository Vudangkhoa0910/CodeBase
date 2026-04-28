"""lane_keep_assist — correction-layer LKA library.

Pure-Python building blocks used by the ROS 2 nodes. Importing this module
must NOT require rclpy so that the logic can be unit-tested and replayed
offline.
"""

from lane_keep_assist.fusion import (
    MASK_BY_CODE,
    MASK_CODE,
    FusionConfig,
    FusionResult,
    FusionState,
    MaskReason,
)
from lane_keep_assist.scenarios import SCENARIOS, ScenarioTick
from lane_keep_assist.servo_status import ServoStatus, parse_servo_status

__all__ = [
    "MASK_BY_CODE",
    "MASK_CODE",
    "FusionConfig",
    "FusionResult",
    "FusionState",
    "MaskReason",
    "SCENARIOS",
    "ScenarioTick",
    "ServoStatus",
    "parse_servo_status",
]

__version__ = "1.0.0"
