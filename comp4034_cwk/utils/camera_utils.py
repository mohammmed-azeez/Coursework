#!/usr/bin/env python3
"""
Camera Utilities

Functions for:
- Extracting camera intrinsics from CameraInfo messages
- Pixel to camera frame coordinate conversion
- Depth value extraction and validation

Author: COMP4034 Student
ROS2 Humble | TurtleBot3 Burger
"""

import numpy as np
from sensor_msgs.msg import CameraInfo


def get_camera_intrinsics(camera_info_msg):
    """
    Extract camera intrinsic parameters from CameraInfo message.
    
    Args:
        camera_info_msg (CameraInfo): ROS2 CameraInfo message
        
    Returns:
        dict: Dictionary containing fx, fy, cx, cy
        
    Example:
        intrinsics = get_camera_intrinsics(camera_info_msg)
        fx = intrinsics['fx']
    """
    # Camera matrix K is a 3x3 row-major matrix
    # K = [fx  0  cx]
    #     [ 0 fy  cy]
    #     [ 0  0   1]
    K = camera_info_msg.k
    
    intrinsics = {
        'fx': K[0],  # Focal length in x
        'fy': K[4],  # Focal length in y
        'cx': K[2],  # Principal point x
        'cy': K[5]   # Principal point y
    }
    
    return intrinsics


def pixel_to_camera_frame(u, v, depth, fx, fy, cx, cy):
    """
    Convert pixel coordinates (u, v) with depth Z to camera frame coordinates.
    
    Camera frame coordinate system:
    - X: Right
    - Y: Down
    - Z: Forward (depth direction)
    
    Args:
        u (float): Pixel coordinate in x (column)
        v (float): Pixel coordinate in y (row)
        depth (float): Depth value in meters
        fx (float): Focal length in x
        fy (float): Focal length in y
        cx (float): Principal point x
        cy (float): Principal point y
        
    Returns:
        tuple: (X, Y, Z) coordinates in camera frame
        
    Formula:
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy
        Z = depth
    """
    if depth <= 0:
        return None
        
    X = (u - cx) * depth / fx
    Y = (v - cy) * depth / fy
    Z = depth
    
    return (X, Y, Z)


def validate_depth(depth, min_depth=0.2, max_depth=4.0):
    """
    Validate depth value is within acceptable range.
    
    Args:
        depth (float): Depth value in meters
        min_depth (float): Minimum valid depth (default 0.2m)
        max_depth (float): Maximum valid depth (default 4.0m)
        
    Returns:
        bool: True if depth is valid, False otherwise
    """
    if depth is None or np.isnan(depth) or np.isinf(depth):
        return False
        
    return min_depth <= depth <= max_depth


def extract_depth_at_point(depth_image, u, v):
    """
    Extract depth value at specific pixel location.
    
    Args:
        depth_image (numpy.ndarray): Depth image (Height x Width)
        u (int): Pixel x coordinate
        v (int): Pixel y coordinate
        
    Returns:
        float: Depth value in meters, or None if invalid
    """
    height, width = depth_image.shape[:2]
    
    # Ensure coordinates are within image bounds
    if u < 0 or u >= width or v < 0 or v >= height:
        return None
        
    depth = depth_image[v, u]
    
    # Handle different depth image encodings
    # Some depth images are in millimeters, others in meters
    if depth > 100:  # Likely in millimeters
        depth = depth / 1000.0
        
    return depth if not np.isnan(depth) and not np.isinf(depth) else None
