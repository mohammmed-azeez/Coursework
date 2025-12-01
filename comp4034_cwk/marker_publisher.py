#!/usr/bin/env python3
"""
Marker Publisher Node - RViz Visualization

Responsibilities:
- Publish visualization markers for detected objects
- Display red spheres for fire hydrants
- Display green spheres for trash bins
- Add text labels above markers
- Maintain unique marker IDs

Author: COMP4034 Student
ROS2 Humble | TurtleBot3 Burger
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker
import json
import math


class MarkerPublisherNode(Node):
    """
    Marker publisher node for RViz object visualization.
    
    Subscribes to:
    - /detected_objects: JSON string with object detections
    
    Publishes to:
    - /visualization_marker: Individual markers for RViz
    """
    
    def __init__(self):
        """Initialize the marker publisher node."""
        super().__init__('marker_publisher')
        
        # Declare parameters
        self.declare_parameter('marker_scale', 0.2)
        self.declare_parameter('text_height', 0.4)
        self.declare_parameter('duplicate_radius', 0.3)
        
        # Get parameters
        self.marker_scale = self.get_parameter('marker_scale').value
        self.text_height = self.get_parameter('text_height').value
        self.duplicate_radius = self.get_parameter('duplicate_radius').value
        
        # Marker tracking
        self.published_markers = []  # List of published marker locations and types
        self.marker_id_counter = 0  # Counter for unique marker IDs
        
        # Separate counters for each object type
        self.hydrant_count = 0
        self.bin_count = 0
        
        # Subscriber to object detections
        self.detection_sub = self.create_subscription(
            String,
            '/detected_objects',
            self.detection_callback,
            10
        )
        
        # Publisher for visualization markers
        self.marker_pub = self.create_publisher(
            Marker,
            '/visualization_marker',
            10
        )
        
        self.get_logger().info("Marker Publisher Node initialized")
        self.get_logger().info(f"Marker scale: {self.marker_scale}")
        self.get_logger().info(f"Text height: {self.text_height}")
        self.get_logger().info(f"Duplicate radius: {self.duplicate_radius}m")
    
    def detection_callback(self, msg):
        """
        Handle detected object messages and create markers.
        
        Args:
            msg (String): JSON string containing detection information
        """
        try:
            # Parse JSON detection
            detection = json.loads(msg.data)
            
            object_type = detection.get('object_type')
            map_x = detection.get('map_x')
            map_y = detection.get('map_y')
            map_z = detection.get('map_z', 0.0)
            
            # Check for duplicate marker
            if self.is_duplicate_marker(object_type, map_x, map_y):
                self.get_logger().debug(
                    f"Skipping duplicate marker for {object_type} near ({map_x:.2f}, {map_y:.2f})"
                )
                return
            
            # Create and publish markers
            self.publish_object_markers(object_type, map_x, map_y, map_z)
            
            # Record this marker
            self.published_markers.append({
                'object_type': object_type,
                'map_x': map_x,
                'map_y': map_y
            })
            
        except Exception as e:
            self.get_logger().error(f"Error processing detection for marker: {e}")
    
    def is_duplicate_marker(self, object_type, map_x, map_y):
        """
        Check if a marker already exists near this location.
        
        Args:
            object_type (str): Type of object ('hydrant' or 'bin')
            map_x (float): X coordinate in map frame
            map_y (float): Y coordinate in map frame
            
        Returns:
            bool: True if duplicate, False otherwise
        """
        for marker in self.published_markers:
            # Only check markers of same type
            if marker['object_type'] == object_type:
                dx = map_x - marker['map_x']
                dy = map_y - marker['map_y']
                distance = math.sqrt(dx**2 + dy**2)
                
                # If within duplicate radius, consider it a duplicate
                if distance < self.duplicate_radius:
                    return True
        
        return False
    
    def publish_object_markers(self, object_type, map_x, map_y, map_z):
        """
        Create and publish sphere and text markers for an object.
        
        Args:
            object_type (str): Type of object ('hydrant' or 'bin')
            map_x (float): X coordinate in map frame
            map_y (float): Y coordinate in map frame
            map_z (float): Z coordinate in map frame
        """
        # Determine namespace and color based on object type
        if object_type == 'hydrant':
            namespace = 'hydrants'
            color_r, color_g, color_b = 1.0, 0.0, 0.0  # Red
            self.hydrant_count += 1
            object_count = self.hydrant_count
            display_name = 'Hydrant'
        elif object_type == 'bin':
            namespace = 'bins'
            color_r, color_g, color_b = 0.0, 1.0, 0.0  # Green
            self.bin_count += 1
            object_count = self.bin_count
            display_name = 'Bin'
        else:
            self.get_logger().warning(f"Unknown object type: {object_type}")
            return
        
        # Create sphere marker
        sphere_marker = self.create_sphere_marker(
            namespace, map_x, map_y, map_z,
            color_r, color_g, color_b
        )
        
        # Create text marker
        text_marker = self.create_text_marker(
            namespace, map_x, map_y, map_z,
            f"{display_name} #{object_count}"
        )
        
        # Publish both markers
        self.marker_pub.publish(sphere_marker)
        self.marker_pub.publish(text_marker)
        
        self.get_logger().info(
            f"Published marker for {object_type} at ({map_x:.2f}, {map_y:.2f}) "
            f"with id {sphere_marker.id}"
        )
    
    def create_sphere_marker(self, namespace, x, y, z, color_r, color_g, color_b):
        """
        Create a sphere marker at the object location.
        
        Args:
            namespace (str): Marker namespace ('hydrants' or 'bins')
            x, y, z (float): Position coordinates
            color_r, color_g, color_b (float): RGB color values (0.0-1.0)
            
        Returns:
            Marker: Configured sphere marker
        """
        marker = Marker()
        
        # Header
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        
        # Namespace and ID
        marker.ns = namespace
        marker.id = self.marker_id_counter
        self.marker_id_counter += 1
        
        # Type and action
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        # Position (slightly above ground to be visible)
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.1  # Slight offset from ground
        
        # Orientation (default)
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0
        
        # Scale
        marker.scale.x = self.marker_scale
        marker.scale.y = self.marker_scale
        marker.scale.z = self.marker_scale
        
        # Color
        marker.color.r = color_r
        marker.color.g = color_g
        marker.color.b = color_b
        marker.color.a = 1.0  # Fully opaque
        
        # Lifetime (0 = forever)
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0
        
        return marker
    
    def create_text_marker(self, namespace, x, y, z, text):
        """
        Create a text marker above the object.
        
        Args:
            namespace (str): Marker namespace
            x, y, z (float): Base position coordinates
            text (str): Text to display
            
        Returns:
            Marker: Configured text marker
        """
        marker = Marker()
        
        # Header
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        
        # Namespace and ID (use separate ID from sphere)
        marker.ns = namespace + '_text'
        marker.id = self.marker_id_counter
        self.marker_id_counter += 1
        
        # Type and action
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        
        # Position (above the sphere)
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = self.text_height
        
        # Orientation (not used for text)
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0
        
        # Scale (text height)
        marker.scale.x = 0.0  # Not used for text
        marker.scale.y = 0.0  # Not used for text
        marker.scale.z = 0.15  # Text height in meters
        
        # Color (white text)
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        
        # Text content
        marker.text = text
        
        # Lifetime (0 = forever)
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0
        
        return marker


def main(args=None):
    """Main entry point for marker publisher node."""
    rclpy.init(args=args)
    
    marker_publisher = MarkerPublisherNode()
    
    try:
        rclpy.spin(marker_publisher)
    except KeyboardInterrupt:
        pass
    finally:
        marker_publisher.get_logger().info("Shutting down marker publisher node")
        marker_publisher.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
