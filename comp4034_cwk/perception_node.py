#!/usr/bin/env python3
"""
Perception Node - Vision-based Object Detection

Responsibilities:
- Subscribe to camera image and depth streams
- Detect red fire hydrants using HSV filtering
- Detect green trash bins using HSV filtering
- Convert pixel coordinates to map frame using TF
- Publish detected object information

Author: COMP4034 Student
ROS2 Humble | TurtleBot3 Burger
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from cv_bridge import CvBridge
import json
import numpy as np

# Import utility modules
from .utils.camera_utils import (
    get_camera_intrinsics,
    pixel_to_camera_frame,
    validate_depth,
    extract_depth_at_point
)
from .utils.vision_utils import detect_coloured_object
from .utils.transform_utils import TransformManager


class PerceptionNode(Node):
    """
    Perception node for vision-based object detection and localization.
    
    Subscribes to:
    - /camera/image_raw: RGB camera image
    - /camera/camera_info: Camera intrinsic parameters
    - /camera/depth/image_raw: Depth image
    
    Publishes to:
    - /detected_objects: JSON string with object detections
    """
    
    def __init__(self):
        """Initialize the perception node."""
        super().__init__('perception_node')
        
        # Bridge for converting ROS images to OpenCV format
        self.bridge = CvBridge()
        
        # Camera intrinsics (populated from camera_info)
        self.camera_intrinsics = None
        self.camera_info_received = False
        
        # Latest depth image
        self.latest_depth_image = None
        
        # Transform manager for coordinate conversions
        self.tf_manager = TransformManager(self)
        
        # Detection parameters
        self.min_contour_area = 500  # Minimum pixels for valid detection
        self.detection_cooldown = 2.0  # Seconds between detections of same object
        self.last_detection_time = self.get_clock().now()
        
        # Set of detected objects to prevent duplicates (format: "type_x_y")
        self.detected_objects_set = set()
        self.duplicate_threshold = 0.5  # meters
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )
        
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/camera_info',
            self.camera_info_callback,
            10
        )
        
        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth/image_raw',
            self.depth_callback,
            10
        )
        
        # Publisher for detected objects
        self.detection_pub = self.create_publisher(
            String,
            '/detected_objects',
            10
        )
        
        self.get_logger().info("Perception Node initialized")
        self.get_logger().info("Waiting for camera info...")
    
    def camera_info_callback(self, msg):
        """
        Callback for camera info messages.
        Extracts and stores camera intrinsic parameters.
        
        Args:
            msg (CameraInfo): Camera information message
        """
        if not self.camera_info_received:
            self.camera_intrinsics = get_camera_intrinsics(msg)
            self.camera_info_received = True
            
            self.get_logger().info(
                f"Camera intrinsics received: "
                f"fx={self.camera_intrinsics['fx']:.2f}, "
                f"fy={self.camera_intrinsics['fy']:.2f}, "
                f"cx={self.camera_intrinsics['cx']:.2f}, "
                f"cy={self.camera_intrinsics['cy']:.2f}"
            )
    
    def depth_callback(self, msg):
        """
        Callback for depth image messages.
        Stores the latest depth image for processing.
        
        Args:
            msg (Image): Depth image message
        """
        try:
            # Convert depth image to OpenCV format
            # Depth images are typically 32FC1 or 16UC1
            if msg.encoding == '32FC1':
                self.latest_depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
            elif msg.encoding == '16UC1':
                self.latest_depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
            else:
                self.latest_depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
                
        except Exception as e:
            self.get_logger().error(f"Error converting depth image: {e}")
    
    def image_callback(self, msg):
        """
        Main callback for RGB image processing.
        Performs object detection and publishes results.
        
        Args:
            msg (Image): RGB image message
        """
        # Wait for camera intrinsics
        if not self.camera_info_received:
            return
        
        # Check if depth image is available
        if self.latest_depth_image is None:
            self.get_logger().warn("No depth image available yet", throttle_duration_sec=5.0)
            return
        
        try:
            # Convert ROS image to OpenCV format (RGB)
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            
            # Perform color-based object detection
            detection = detect_coloured_object(cv_image, min_area=self.min_contour_area)
            
            # Check if an object was detected
            if detection['object_type'] is None:
                # No object detected - this is normal, no warning needed
                return
            
            # Extract detection information
            object_type = detection['object_type']
            u = detection['centroid_u']
            v = detection['centroid_v']
            area = detection['area']
            
            self.get_logger().info(
                f"Detected {object_type} at pixel ({u}, {v}) with area {area}",
                throttle_duration_sec=1.0
            )
            
            # Extract depth at centroid
            depth = extract_depth_at_point(self.latest_depth_image, u, v)
            
            # Validate depth
            if not validate_depth(depth):
                self.get_logger().warning(
                    f"Invalid depth {depth} at ({u}, {v}) - skipping detection"
                )
                return
            
            # Convert pixel coordinates to camera frame
            camera_point = pixel_to_camera_frame(
                u, v, depth,
                self.camera_intrinsics['fx'],
                self.camera_intrinsics['fy'],
                self.camera_intrinsics['cx'],
                self.camera_intrinsics['cy']
            )
            
            if camera_point is None:
                self.get_logger().error("Failed to convert to camera frame")
                return
            
            self.get_logger().debug(
                f"Camera frame: X={camera_point[0]:.3f}, "
                f"Y={camera_point[1]:.3f}, Z={camera_point[2]:.3f}"
            )
            
            # Transform to map frame
            map_point = self.tf_manager.camera_to_map(
                camera_point,
                timestamp=rclpy.time.Time.from_msg(msg.header.stamp)
            )
            
            if map_point is None:
                self.get_logger().warning("Failed to transform to map frame")
                return
            
            map_x, map_y, map_z = map_point
            
            # Check for duplicate detection
            if self.is_duplicate_detection(object_type, map_x, map_y):
                self.get_logger().debug(
                    f"Duplicate {object_type} detection at ({map_x:.2f}, {map_y:.2f}) - ignoring"
                )
                return
            
            # Log successful detection
            self.get_logger().info(
                f"NEW {object_type.upper()} detected at map coordinates: "
                f"x={map_x:.3f}, y={map_y:.3f}, z={map_z:.3f}"
            )
            
            # Create detection message
            detection_msg = {
                'object_type': object_type,
                'map_x': float(map_x),
                'map_y': float(map_y),
                'map_z': float(map_z),
                'timestamp': self.get_clock().now().to_msg().sec,
                'confidence': float(area)  # Use contour area as confidence metric
            }
            
            # Publish detection
            detection_str = String()
            detection_str.data = json.dumps(detection_msg)
            self.detection_pub.publish(detection_str)
            
            # Record this detection to prevent duplicates
            self.record_detection(object_type, map_x, map_y)
            
        except Exception as e:
            self.get_logger().error(f"Error in image processing: {e}")
    
    def is_duplicate_detection(self, object_type, map_x, map_y):
        """
        Check if this detection is a duplicate of a previous one.
        
        Args:
            object_type (str): Type of object ('hydrant' or 'bin')
            map_x (float): X coordinate in map frame
            map_y (float): Y coordinate in map frame
            
        Returns:
            bool: True if duplicate, False otherwise
        """
        for detected in self.detected_objects_set:
            parts = detected.split('_')
            det_type = parts[0]
            det_x = float(parts[1])
            det_y = float(parts[2])
            
            if det_type == object_type:
                distance = np.sqrt((map_x - det_x)**2 + (map_y - det_y)**2)
                if distance < self.duplicate_threshold:
                    return True
        
        return False
    
    def record_detection(self, object_type, map_x, map_y):
        """
        Record a detection to prevent future duplicates.
        
        Args:
            object_type (str): Type of object
            map_x (float): X coordinate
            map_y (float): Y coordinate
        """
        detection_key = f"{object_type}_{map_x:.2f}_{map_y:.2f}"
        self.detected_objects_set.add(detection_key)


def main(args=None):
    """Main entry point for perception node."""
    rclpy.init(args=args)
    
    perception_node = PerceptionNode()
    
    try:
        rclpy.spin(perception_node)
    except KeyboardInterrupt:
        pass
    finally:
        perception_node.get_logger().info("Shutting down perception node")
        perception_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
