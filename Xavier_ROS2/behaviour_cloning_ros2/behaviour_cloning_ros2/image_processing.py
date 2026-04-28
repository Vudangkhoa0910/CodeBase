#!/usr/bin/env python3
"""
Image processing utilities for behaviour cloning models (ROS2 version).

This module provides functions for image preprocessing and normalization
that are used across different behavior cloning models.
"""

import cv2
import numpy as np
from .config import config

# Get image processing config
image_config = config["image_processing"]
RESIZE_DIM = tuple(image_config.get("resize_dim", (256, 256)))
NORM_MEAN = tuple(image_config.get("normalization_mean", (0.485, 0.456, 0.406)))
NORM_STD = tuple(image_config.get("normalization_std", (0.229, 0.224, 0.225)))


def center_crop(img, dim):
    """
    Returns center cropped image.
    
    Args:
        img: Image to be center cropped
        dim: Dimensions (width, height) to be cropped from center
        
    Returns:
        Center cropped image
    """
    width, height = img.shape[1], img.shape[0]
    # Process crop width and height for max available dimension
    crop_width = dim[0] if dim[0] < img.shape[1] else img.shape[1]
    crop_height = dim[1] if dim[1] < img.shape[0] else img.shape[0] 

    mid_x, mid_y = int(width/2), int(height/2)
    cw2, ch2 = int(crop_width/2), int(crop_height/2) 
    crop_img = img[mid_y-ch2:mid_y+ch2, mid_x-cw2:mid_x+cw2]
    return crop_img


def normalize_cv2(img, mean, denominator):
    """
    Normalize image using optimized OpenCV operations.
    
    Args:
        img: Input image (numpy array)
        mean: Mean values for normalization
        denominator: Reciprocal of standard deviation
        
    Returns:
        Normalized image
    """
    # Handle dimension mismatches
    if mean.shape and len(mean) != 4 and mean.shape != img.shape:
        mean = np.array(mean.tolist() + [0] * (4 - len(mean)), dtype=np.float64)
    if not denominator.shape:
        denominator = np.array([denominator.tolist()] * 4, dtype=np.float64)
    elif len(denominator) != 4 and denominator.shape != img.shape:
        denominator = np.array(denominator.tolist() + [1] * (4 - len(denominator)), dtype=np.float64)

    # Use optimized OpenCV operations
    img = np.ascontiguousarray(img.astype("float32"))
    cv2.subtract(img, mean.astype(np.float64), img)
    cv2.multiply(img, denominator.astype(np.float64), img)
    return img


def normalize_numpy(img, mean, denominator):
    """
    Normalize image using NumPy operations (fallback).
    
    Args:
        img: Input image (numpy array)
        mean: Mean values for normalization
        denominator: Reciprocal of standard deviation
        
    Returns:
        Normalized image
    """
    img = img.astype(np.float32)
    img -= mean
    img *= denominator
    return img


def normalize(img, mean=NORM_MEAN, std=NORM_STD, max_pixel_value=255.0):
    """
    Normalize image with mean and standard deviation.
    
    Args:
        img: Image to normalize
        mean: Mean values for normalization
        std: Standard deviation values for normalization
        max_pixel_value: Maximum pixel value
        
    Returns:
        Normalized image
    """
    mean = np.array(mean, dtype=np.float32)
    mean *= max_pixel_value

    std = np.array(std, dtype=np.float32)
    std *= max_pixel_value

    denominator = np.reciprocal(std, dtype=np.float32)

    # Choose optimized method based on image format
    if img.ndim == 3 and img.shape[-1] == 3:
        return normalize_cv2(img, mean, denominator)
    return normalize_numpy(img, mean, denominator)


def preprocess_image(image, resize_dim=RESIZE_DIM, use_bgr=True, crop_ratio=None):
    """
    Preprocess image for model inference.
    
    Args:
        image: Input image (numpy array)
        resize_dim: Output dimensions for resizing
        use_bgr: Whether to keep as BGR (True) or convert to RGB (False)
        crop_ratio: Ratio to crop from top of image (e.g., 1/3)
        
    Returns:
        Preprocessed image ready for model inference
    """
    # Apply cropping if specified
    if crop_ratio is not None:
        crop_height = int(image.shape[0] * crop_ratio)
        image = image[crop_height:, :]
    
    # Resize image
    image = cv2.resize(image, resize_dim)
    
    # Convert color space if needed
    if not use_bgr:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    
    # Normalize
    image = normalize(image, NORM_MEAN, NORM_STD)
    
    # Transpose for PyTorch/ONNX format (HWC -> CHW)
    image = np.transpose(image, [2, 0, 1])
    
    # Add batch dimension
    image = np.expand_dims(image, axis=0).astype(np.float32)
    
    return image


def preprocess_image_bgr(image, resize_dim=RESIZE_DIM):
    """
    Preprocess image for BGR model inference.
    
    Args:
        image: Input image (numpy array) in BGR format
        resize_dim: Output dimensions for resizing
        
    Returns:
        Preprocessed image ready for model inference
    """
    # Resize image
    image = cv2.resize(image, resize_dim)
    
    # Normalize for BGR format (swap mean/std order)
    image = normalize(image, mean=(0.406, 0.456, 0.485), std=(0.225, 0.224, 0.229))
    
    # Transpose for PyTorch/ONNX format (HWC -> CHW)
    image = np.transpose(image, [2, 0, 1])
    
    return image


def preprocess_map(map_image, resize_dim=(128, 128), use_bgr=True):
    """
    Preprocess map image for model inference.
    
    Args:
        map_image: Input map image
        resize_dim: Output dimensions for resizing
        use_bgr: Whether to keep as BGR (True) or convert to RGB (False)
        
    Returns:
        Preprocessed map image
    """
    # Center crop map to 128x128
    h, w = map_image.shape[:2]
    center_x, center_y = w // 2, h // 2
    
    # Get 128x128 crop from center 
    crop_size = min(128, min(h, w))
    half_size = crop_size // 2
    
    map_cropped = map_image[
        center_y - half_size:center_y + half_size,
        center_x - half_size:center_x + half_size
    ]
    
    # Resize if needed
    if resize_dim != (crop_size, crop_size):
        map_cropped = cv2.resize(map_cropped, resize_dim)
    
    # Convert color space if needed
    if not use_bgr:
        map_cropped = cv2.cvtColor(map_cropped, cv2.COLOR_BGR2RGB)
    
    # Normalize to 0-1
    map_cropped = map_cropped / 255.0
    
    # Apply same normalization as camera image
    map_cropped = normalize(map_cropped, NORM_MEAN, NORM_STD)
    
    # Transpose for PyTorch/ONNX format (HWC -> CHW)
    map_cropped = np.transpose(map_cropped, [2, 0, 1])
    
    # Add batch dimension
    map_cropped = np.expand_dims(map_cropped, axis=0).astype(np.float32)
    
    return map_cropped


def convert_map_color(input_map):
    """
    Convert map colors to expected format.
    
    Args:
        input_map: Input map image
        
    Returns:
        Color-converted map image
    """
    new_map = np.full(input_map.shape, [255, 0, 0])
    
    L_limit = np.array([0, 0, 0])  # setting the lower limit 
    U_limit = np.array([70, 70, 70])  # setting the upper limit 
    black_mask = cv2.inRange(input_map, L_limit, U_limit)

    L_limit = np.array([150, 150, 150])  # setting the lower limit 
    U_limit = np.array([255, 255, 255])  # setting the upper limit 
    white_mask = cv2.inRange(input_map, L_limit, U_limit)
    
    new_map[black_mask > 0] = [255, 255, 255]
    new_map[white_mask > 0] = [0, 0, 0]

    return new_map


def convert_map_color_bgr(input_map):
    """
    Convert map colors to expected BGR format.
    
    Args:
        input_map: Input map image
        
    Returns:
        Color-converted map image in BGR format
    """
    new_map = np.full(input_map.shape, [0, 0, 255])
    
    L_limit = np.array([0, 0, 0])  # setting the lower limit 
    U_limit = np.array([70, 70, 70])  # setting the upper limit 
    black_mask = cv2.inRange(input_map, L_limit, U_limit)

    L_limit = np.array([150, 150, 150])  # setting the lower limit 
    U_limit = np.array([255, 255, 255])  # setting the upper limit 
    white_mask = cv2.inRange(input_map, L_limit, U_limit)
    
    new_map[black_mask > 0] = [255, 255, 255]
    new_map[white_mask > 0] = [0, 0, 0]

    return new_map
