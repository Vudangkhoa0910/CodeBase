#!/usr/bin/env python3
"""
Configuration module for behaviour cloning models (ROS2 version).

This module centralizes all configuration parameters for the different
behaviour cloning models to simplify customization and maintenance.
"""

import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import yaml


def get_package_path():
    """Get the package share directory path."""
    try:
        return get_package_share_directory('behaviour_cloning_ros2')
    except Exception:
        # Fallback to local path during development
        return str(Path(os.path.dirname(os.path.abspath(__file__))).parent)


# Base paths
PACKAGE_DIR = get_package_path()
MODELS_DIR = os.path.join(PACKAGE_DIR, "models")
HIGH_CMD_LATENT_DIR = os.path.join(PACKAGE_DIR, "high_cmd_latent")
CONFIG_DIR = os.path.join(PACKAGE_DIR, "config")
MAP_DIR = os.path.join(PACKAGE_DIR, "map")

# Default model paths (override in yaml config)
DEFAULT_MODEL_PATHS = {
    "standard": os.path.join(MODELS_DIR, "bulldog_sumtn_adaptive_full_ocp_pnk_v4_v1_256_e87_a100_bgr.onnx"),
    "no_map": os.path.join(MODELS_DIR, "bulldog_s_umtn_adaptive_full_ocp_pnk_v3_v3_256_e75_a100_bgr.onnx"),
    "multi_cam": os.path.join(MODELS_DIR, "bulldog_mumtn_v2_256_e61_a100.onnx"),
    "multi_cam_bgr": os.path.join(MODELS_DIR, "bulldog_mumtn_3cam_v2_256_e99_a100_bgr.onnx"),
    "high_cmd": os.path.join(MODELS_DIR, "bulldog_sumtn_high_cmd_v1_v0_256_e62_a100_bgr.onnx")
}

# Default image processing parameters
IMAGE_PROCESSING = {
    "resize_dim": (256, 256),
    "normalization_mean": (0.485, 0.456, 0.406),
    "normalization_std": (0.229, 0.224, 0.225),
    "crop_ratio": 1/3,  # Crop top 1/3 of image
    "use_bgr": True     # Use BGR color format (True) or RGB (False)
}

# ONNX Runtime configuration
ONNX_CONFIG = {
    "providers": [
        "TensorrtExecutionProvider",
        "CUDAExecutionProvider",
        "CPUExecutionProvider"
    ],
    "tensorrt_options": {
        "device_id": 0,
        "trt_max_workspace_size": 3221225472,  # 2147483648*2
        "trt_engine_cache_enable": True,
        "trt_fp16_enable": True
    }
}

# System parameters
SYSTEM = {
    "ai_rate": 40,  # Hz
    "angular_offset": 0.005,
    "default_model_type": "standard",  # Options: standard, no_map, multi_cam, multi_cam_bgr, high_cmd
    "total_camera": 3
}

# ROS2 topic configuration
ROS_TOPICS = {
    "drive_state": "/drive_state",
    "camera": {
        "front": "/camera_front/camera/image_raw/compressed",
        "left": "/camera_left/camera/image_raw/compressed",
        "right": "/camera_right/camera/image_raw/compressed",
        "back": "/camera_back/camera/image_raw/compressed"
    },
    "routed_map": "/routed_map",
    "map_status": "/map_status",
    "imu": "/imu/data",
    "odom": "/odom",
    "motion_status": "/motion_stt",
    "robot_status": "/robot_status",
    "robot_offset": "/robot_offset",
    "high_cmd_tele": "/high_cmd_tele",
    "lane_follow_cmd": "/lane_follow_cmd"
}

# Drive control parameters
DRIVE_CONTROL = {
    "lane_follow_vel_linear_x_max": 1.2,
    "lane_follow_vel_angular_z_max": 0.6,
    "increase_steering_coef": 1.0,
    # Speed adjustment polynomial coefficients: y = A*x^3 + B*x^2 + C*x + D
    "polynomial_coeffs": {
        "A": -20.8,
        "B": 22.5,
        "C": -7.17,
        "D": 1.5
    },
    # Obstacle avoidance
    "backup_speed": -0.7,
    "backup_angular": -0.08,
    "escape_speed": 1.5,
    "escape_angular": 0.03,
    "move_back_distance": 15e-4,  # km
    "stuck_wait_time": 2  # seconds
}

# Drive modes
DRIVE_MODES = {
    "RC": 0,       # Remote Control mode
    "TELE": 1,     # Teleoperation mode
    "AI": 2,       # AI autonomous mode
    "JOYSTICK": 3  # Joystick control mode
}

# Load user config if exists
USER_CONFIG_PATH = os.path.join(CONFIG_DIR, "config.yaml")


def load_config():
    """Load and merge user configuration with defaults."""
    config = {
        "model_paths": DEFAULT_MODEL_PATHS.copy(),
        "image_processing": IMAGE_PROCESSING.copy(),
        "onnx_config": ONNX_CONFIG.copy(),
        "system": SYSTEM.copy(),
        "ros_topics": ROS_TOPICS.copy(),
        "drive_control": DRIVE_CONTROL.copy(),
        "drive_modes": DRIVE_MODES.copy(),
        "package_dir": PACKAGE_DIR,
        "models_dir": MODELS_DIR,
        "map_dir": MAP_DIR
    }
    
    # Load user config if exists
    if os.path.exists(USER_CONFIG_PATH):
        try:
            with open(USER_CONFIG_PATH, 'r') as f:
                user_config = yaml.safe_load(f)
                
            # Update config with user values (deep merge)
            if user_config:
                _deep_update(config, user_config)
                
        except Exception as e:
            print(f"Warning: Failed to load user config: {e}")
            
    return config


def _deep_update(d, u):
    """Deep update dictionary d with values from dictionary u."""
    for k, v in u.items():
        if isinstance(v, dict) and k in d and isinstance(d[k], dict):
            _deep_update(d[k], v)
        else:
            d[k] = v


# Create a singleton configuration
config = load_config()
