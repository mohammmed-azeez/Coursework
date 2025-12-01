#!/usr/bin/env python3
"""
Transform Utilities

Functions for:
- TF2 buffer and listener management
- Camera frame to map frame coordinate transformation
- Transform error handling and validation

Author: COMP4034 Student
ROS2 Humble | TurtleBot3 Burger
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, TransformStamped
import tf2_ros
from tf2_ros import TransformException


class TransformManager:
    """
    Manages TF2 transformations for coordinate conversions.
    
    This class handles the TF2 buffer and listener, and provides
    utilities for transforming points between coordinate frames.
    """
    
    def __init__(self, node):
        """
        Initialize TF2 buffer and listener.
        
        Args:
            node (rclpy.node.Node): ROS2 node instance
        """
        self.node = node
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node)
        
        self.node.get_logger().info("Transform Manager initialized")
    
    def camera_to_map(self, camera_point, timestamp=None, camera_frame='camera_link', map_frame='map', timeout=1.0):
        """
        Transform a point from camera frame to map frame.
        
        Args:
            camera_point (tuple): (X, Y, Z) coordinates in camera frame
            timestamp (rclpy.time.Time): Timestamp for transform lookup (default: now)
            camera_frame (str): Name of the camera frame
            map_frame (str): Name of the map frame
            timeout (float): Transform lookup timeout in seconds
            
        Returns:
            tuple: (x, y, z) coordinates in map frame, or None if transform fails
        """
        if camera_point is None:
            return None
            
        # Use provided timestamp or fallback to now
        lookup_time = timestamp if timestamp else rclpy.time.Time()
        
        # Create PointStamped message in camera frame
        point_camera = PointStamped()
        point_camera.header.frame_id = camera_frame
        point_camera.header.stamp = lookup_time.to_msg() if isinstance(lookup_time, rclpy.time.Time) else lookup_time
        point_camera.point.x = float(camera_point[0])
        point_camera.point.y = float(camera_point[1])
        point_camera.point.z = float(camera_point[2])
        
        try:
            # Wait for transform to be available
            if not self.tf_buffer.can_transform(
                map_frame,
                camera_frame,
                point_camera.header.stamp,
                timeout=rclpy.duration.Duration(seconds=timeout)
            ):
                self.node.get_logger().warn(
                    f"Transform from {camera_frame} to {map_frame} not available"
                )
                return None
            
            # Perform transformation
            point_map = self.tf_buffer.transform(point_camera, map_frame)
            
            # Extract transformed coordinates
            map_x = point_map.point.x
            map_y = point_map.point.y
            map_z = point_map.point.z
            
            return (map_x, map_y, map_z)
            
        except TransformException as ex:
            self.node.get_logger().error(
                f"Transform failed: {ex}"
            )
            return None
    
    def get_transform(self, target_frame, source_frame, timeout=1.0):
        """
        Get transform from source frame to target frame.
        
        Args:
            target_frame (str): Target coordinate frame
            source_frame (str): Source coordinate frame
            timeout (float): Transform lookup timeout in seconds
            
        Returns:
            TransformStamped: Transform message, or None if unavailable
        """
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=timeout)
            )
            return transform
            
        except TransformException as ex:
            self.node.get_logger().warn(
                f"Could not get transform from {source_frame} to {target_frame}: {ex}"
            )
            return None


# Standalone helper function for simple use cases
def camera_to_map(tf_manager, camera_point, camera_frame='camera_link', map_frame='map'):
    """
    Convenience function to transform camera coordinates to map coordinates.
    
    Args:
        tf_manager (TransformManager): Transform manager instance
        camera_point (tuple): (X, Y, Z) in camera frame
        camera_frame (str): Camera frame name
        map_frame (str): Map frame name
        
    Returns:
        tuple: (x, y, z) in map frame, or None if failed
    """
    return tf_manager.camera_to_map(camera_point, camera_frame, map_frame)
