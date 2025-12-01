#!/usr/bin/env python3
"""
Vision Processing Utilities

Functions for:
- HSV color space filtering (red hydrants, green bins)
- Morphological operations (noise removal)
- Contour detection and centroid calculation
- Area thresholding and validation

Author: COMP4034 Student
ROS2 Humble | TurtleBot3 Burger
"""

import cv2
import numpy as np


# HSV Color Ranges (as specified in master requirements)
# Red Fire Hydrant - Dual range to handle HSV wrap-around
RED_HSV_RANGE_1 = {
    'lower': np.array([0, 120, 70]),
    'upper': np.array([10, 255, 255])
}

RED_HSV_RANGE_2 = {
    'lower': np.array([170, 120, 70]),
    'upper': np.array([180, 255, 255])
}

# Green Trash Bin
GREEN_HSV_RANGE = {
    'lower': np.array([40, 40, 40]),
    'upper': np.array([90, 255, 255])
}


def apply_morphological_operations(mask):
    """
    Apply morphological operations to clean up binary mask.
    
    Operations:
    1. Morphological close - Fill small holes
    2. Morphological open - Remove small noise
    
    Args:
        mask (numpy.ndarray): Binary mask image
        
    Returns:
        numpy.ndarray: Cleaned binary mask
    """
    # Define kernels for morphological operations
    kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    
    # Morphological close: removes small dark spots (holes)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_close)
    
    # Morphological open: removes small bright spots (noise)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open)
    
    return mask


def detect_red_object(hsv_image, min_area=500):
    """
    Detect red objects (fire hydrants) using dual-range HSV filtering.
    
    Args:
        hsv_image (numpy.ndarray): HSV color space image
        min_area (int): Minimum contour area threshold
        
    Returns:
        tuple: (centroid_u, centroid_v, area) or (None, None, 0) if not found
    """
    # Create two masks for red color (wraps around HSV hue circle)
    mask1 = cv2.inRange(hsv_image, RED_HSV_RANGE_1['lower'], RED_HSV_RANGE_1['upper'])
    mask2 = cv2.inRange(hsv_image, RED_HSV_RANGE_2['lower'], RED_HSV_RANGE_2['upper'])
    
    # Combine both red masks
    red_mask = cv2.bitwise_or(mask1, mask2)
    
    # Apply morphological operations
    red_mask = apply_morphological_operations(red_mask)
    
    # Find contours
    contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    if not contours:
        return None, None, 0
    
    # Find largest contour
    largest_contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest_contour)
    
    # Validate area threshold
    if area < min_area:
        return None, None, 0
    
    # Calculate centroid using image moments
    M = cv2.moments(largest_contour)
    if M['m00'] == 0:
        return None, None, 0
        
    centroid_u = int(M['m10'] / M['m00'])
    centroid_v = int(M['m01'] / M['m00'])
    
    return centroid_u, centroid_v, area


def detect_green_object(hsv_image, min_area=500):
    """
    Detect green objects (trash bins) using single-range HSV filtering.
    
    Args:
        hsv_image (numpy.ndarray): HSV color space image
        min_area (int): Minimum contour area threshold
        
    Returns:
        tuple: (centroid_u, centroid_v, area) or (None, None, 0) if not found
    """
    # Create mask for green color
    green_mask = cv2.inRange(hsv_image, GREEN_HSV_RANGE['lower'], GREEN_HSV_RANGE['upper'])
    
    # Apply morphological operations
    green_mask = apply_morphological_operations(green_mask)
    
    # Find contours
    contours, _ = cv2.findContours(green_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    
    if not contours:
        return None, None, 0
    
    # Find largest contour
    largest_contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(largest_contour)
    
    # Validate area threshold
    if area < min_area:
        return None, None, 0
    
    # Calculate centroid using image moments
    M = cv2.moments(largest_contour)
    if M['m00'] == 0:
        return None, None, 0
        
    centroid_u = int(M['m10'] / M['m00'])
    centroid_v = int(M['m01'] / M['m00'])
    
    return centroid_u, centroid_v, area


def detect_coloured_object(rgb_image, min_area=500):
    """
    Detect both red and green colored objects in image.
    
    Priority: If both colors detected, return the one with larger area.
    
    Args:
        rgb_image (numpy.ndarray): RGB color space image
        min_area (int): Minimum contour area threshold
        
    Returns:
        dict: Detection result with keys:
            - 'object_type': 'hydrant', 'bin', or None
            - 'centroid_u': pixel x coordinate
            - 'centroid_v': pixel y coordinate
            - 'area': contour area
    """
    # Convert RGB to HSV color space
    hsv_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2HSV)
    
    # Detect red objects (fire hydrants)
    red_u, red_v, red_area = detect_red_object(hsv_image, min_area)
    
    # Detect green objects (trash bins)
    green_u, green_v, green_area = detect_green_object(hsv_image, min_area)
    
    # Determine which object to report based on area (prioritize larger detection)
    result = {
        'object_type': None,
        'centroid_u': None,
        'centroid_v': None,
        'area': 0
    }
    
    if red_area >= green_area and red_area > 0:
        result['object_type'] = 'hydrant'
        result['centroid_u'] = red_u
        result['centroid_v'] = red_v
        result['area'] = red_area
    elif green_area > 0:
        result['object_type'] = 'bin'
        result['centroid_u'] = green_u
        result['centroid_v'] = green_v
        result['area'] = green_area
    
    return result
