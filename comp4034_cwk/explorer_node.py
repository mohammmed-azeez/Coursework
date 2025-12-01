#!/usr/bin/env python3
"""
Explorer Node - Autonomous Navigation and Behavior Control

Responsibilities:
- Implement state machine (EXPLORE, APPROACH_OBJECT, REPORT_OBJECT, AVOID_OBSTACLE)
- Manage waypoint-based exploration strategy
- Interface with Nav2 for navigation goals
- Monitor LaserScan for collision avoidance
- Coordinate object detection responses

Author: COMP4034 Student
ROS2 Humble | TurtleBot3 Burger
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

import json
import yaml
import os
from enum import Enum
import math
from ament_index_python.packages import get_package_share_directory


class RobotState(Enum):
    """Enumeration of robot behavior states."""
    IDLE = 0
    EXPLORE = 1
    APPROACH_OBJECT = 2
    REPORT_OBJECT = 3
    AVOID_OBSTACLE = 4


class ExplorerNode(Node):
    """
    Explorer node for autonomous navigation and behavior control.
    
    Implements a state machine to coordinate:
    - Waypoint-based exploration
    - Object detection response
    - Obstacle avoidance
    - Object approach and reporting
    """
    
    def __init__(self):
        """Initialize the explorer node."""
        super().__init__('explorer_node')
        
        # Declare parameters
        self.declare_parameter('waypoints_file', 'waypoints.yaml')
        self.declare_parameter('safe_distance', 0.25)
        self.declare_parameter('stand_off_distance', 0.8)
        self.declare_parameter('mission_timeout', 290.0)
        self.declare_parameter('duplicate_threshold', 0.5)
        
        # Get parameters
        self.waypoints_file = self.get_parameter('waypoints_file').value
        self.safe_distance = self.get_parameter('safe_distance').value
        self.stand_off_distance = self.get_parameter('stand_off_distance').value
        self.mission_timeout = self.get_parameter('mission_timeout').value
        self.duplicate_threshold = self.get_parameter('duplicate_threshold').value
        
        # State machine
        self.current_state = RobotState.IDLE
        
        # Waypoint management
        self.waypoints = []
        self.current_waypoint_index = 0
        self.load_waypoints()
        
        # Object tracking
        self.detected_objects = []  # List of detected objects
        self.current_detection = None  # Current object being approached
        
        # Obstacle detection
        self.obstacle_detected = False
        self.min_scan_range = float('inf')
        
        # Mission timer
        self.mission_start_time = self.get_clock().now()
        self.mission_active = True
        
        # Nav2 Action Client
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.current_goal_handle = None
        self.nav_goal_active = False
        
        # Subscribers
        self.detection_sub = self.create_subscription(
            String,
            '/detected_objects',
            self.detection_callback,
            10
        )
        
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10
        )
        self.current_pose = None
        
        # State machine timer (10 Hz)
        self.state_timer = self.create_timer(0.1, self.state_machine_update)
        
        # Mission timer check (1 Hz)
        self.mission_timer = self.create_timer(1.0, self.check_mission_timeout)
        
        self.get_logger().info("Explorer Node initialized")
        self.get_logger().info(f"Loaded {len(self.waypoints)} waypoints")
        self.get_logger().info(f"Mission timeout: {self.mission_timeout}s")
        
        # Wait for Nav2 action server
        self.get_logger().info("Waiting for Nav2 action server...")
        self.nav_client.wait_for_server()
        self.get_logger().info("Nav2 action server available")
        
        # Start exploration
        self.transition_to_state(RobotState.EXPLORE)
    
    def load_waypoints(self):
        """Load waypoints from YAML configuration file."""
        try:
            # Try to load from package share directory
            package_share = get_package_share_directory('comp4034_cwk')
            waypoints_path = os.path.join(package_share, 'config', self.waypoints_file)
            
            # If not found, try relative path
            if not os.path.exists(waypoints_path):
                waypoints_path = self.waypoints_file
            
            with open(waypoints_path, 'r') as f:
                config = yaml.safe_load(f)
                
            if 'waypoints' in config:
                self.waypoints = config['waypoints']
            else:
                self.get_logger().error("No 'waypoints' key found in YAML")
                self.waypoints = []
                
        except Exception as e:
            self.get_logger().error(f"Failed to load waypoints: {e}")
            # Use default waypoints if loading fails
            self.waypoints = [
                {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
                {'x': 1.0, 'y': 0.0, 'yaw': 0.0},
                {'x': 1.0, 'y': 1.0, 'yaw': 1.57},
            ]
            self.get_logger().warning("Using default waypoints")
    
    def detection_callback(self, msg):
        """
        Handle detected object messages from perception node.
        
        Args:
            msg (String): JSON string containing detection information
        """
        try:
            detection = json.loads(msg.data)
            
            object_type = detection.get('object_type')
            map_x = detection.get('map_x')
            map_y = detection.get('map_y')
            map_z = detection.get('map_z', 0.0)
            
            # Check if this is a duplicate detection
            if self.is_duplicate_detection(object_type, map_x, map_y):
                self.get_logger().debug(
                    f"Duplicate {object_type} detection ignored at ({map_x:.2f}, {map_y:.2f})"
                )
                return
            
            self.get_logger().info(
                f"New {object_type} detected at ({map_x:.3f}, {map_y:.3f})"
            )
            
            # Store current detection
            self.current_detection = detection
            
            # Trigger approach behavior if in EXPLORE state
            if self.current_state == RobotState.EXPLORE:
                self.transition_to_state(RobotState.APPROACH_OBJECT)
                
        except Exception as e:
            self.get_logger().error(f"Error parsing detection message: {e}")
    
    def scan_callback(self, msg):
        """
        Monitor laser scan for obstacle detection.
        
        Args:
            msg (LaserScan): Laser scan message
        """
        # Filter out invalid ranges (inf, nan)
        valid_ranges = [r for r in msg.ranges if not math.isinf(r) and not math.isnan(r) and r > 0]
        
        if valid_ranges:
            self.min_scan_range = min(valid_ranges)
            
            # Check if obstacle is within safety distance
            if self.min_scan_range < self.safe_distance:
                if not self.obstacle_detected:
                    self.obstacle_detected = True
                    self.get_logger().warning(
                        f"Obstacle detected at {self.min_scan_range:.2f}m"
                    )
                    
                    # Transition to AVOID_OBSTACLE if in EXPLORE state
                    if self.current_state == RobotState.EXPLORE:
                        self.transition_to_state(RobotState.AVOID_OBSTACLE)
            else:
                if self.obstacle_detected:
                    self.obstacle_detected = False
                    self.get_logger().info("Obstacle cleared")
                    
                    # Return to EXPLORE if in AVOID_OBSTACLE state
                    if self.current_state == RobotState.AVOID_OBSTACLE:
                        self.transition_to_state(RobotState.EXPLORE)
    
    def pose_callback(self, msg):
        """Update robot's current pose."""
        self.current_pose = msg.pose.pose
    
    def state_machine_update(self):
        """Main state machine update loop."""
        if not self.mission_active:
            return
        
        # Execute state-specific behavior
        if self.current_state == RobotState.IDLE:
            pass  # Do nothing
            
        elif self.current_state == RobotState.EXPLORE:
            self.execute_explore_state()
            
        elif self.current_state == RobotState.APPROACH_OBJECT:
            self.execute_approach_state()
            
        elif self.current_state == RobotState.REPORT_OBJECT:
            self.execute_report_state()
            
        elif self.current_state == RobotState.AVOID_OBSTACLE:
            self.execute_avoid_state()
    
    def execute_explore_state(self):
        """Execute EXPLORE state behavior."""
        # If no active navigation goal, send next waypoint
        if not self.nav_goal_active:
            if len(self.waypoints) > 0:
                self.send_waypoint_goal()
    
    def execute_approach_state(self):
        """Execute APPROACH_OBJECT state behavior."""
        # Send navigation goal to approach object (if not already sent)
        if not self.nav_goal_active and self.current_detection is not None:
            self.send_approach_goal()
    
    def execute_report_state(self):
        """Execute REPORT_OBJECT state behavior."""
        # Report the object
        if self.current_detection is not None:
            obj_type = self.current_detection['object_type']
            map_x = self.current_detection['map_x']
            map_y = self.current_detection['map_y']
            
            self.get_logger().info(
                f"╔══════════════════════════════════════╗"
            )
            self.get_logger().info(
                f"║ OBJECT REPORTED: {obj_type.upper():20s} ║"
            )
            self.get_logger().info(
                f"║ Location: ({map_x:6.2f}, {map_y:6.2f})      ║"
            )
            self.get_logger().info(
                f"╚══════════════════════════════════════╝"
            )
            
            # Add to detected objects list
            self.detected_objects.append(self.current_detection)
            self.current_detection = None
        
        # Transition back to EXPLORE
        self.transition_to_state(RobotState.EXPLORE)
    
    def execute_avoid_state(self):
        """Execute AVOID_OBSTACLE state behavior."""
        # Cancel current navigation goal if active
        if self.nav_goal_active:
            self.cancel_navigation_goal()
        
        # Stay in this state until obstacle is cleared (handled in scan_callback)
    
    def send_waypoint_goal(self):
        """Send navigation goal for current waypoint."""
        if not self.waypoints:
            self.get_logger().warning("No waypoints available")
            return
        
        waypoint = self.waypoints[self.current_waypoint_index]
        
        # Create goal message
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_pose_stamped(
            waypoint['x'],
            waypoint['y'],
            waypoint.get('yaw', 0.0)
        )
        
        self.get_logger().info(
            f"Navigating to waypoint {self.current_waypoint_index + 1}/{len(self.waypoints)}: "
            f"({waypoint['x']:.2f}, {waypoint['y']:.2f})"
        )
        
        # Send goal
        send_goal_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.nav_feedback_callback
        )
        send_goal_future.add_done_callback(self.nav_goal_response_callback)
        
        self.nav_goal_active = True
        
        # Move to next waypoint (loop around)
        self.current_waypoint_index = (self.current_waypoint_index + 1) % len(self.waypoints)
    
    def send_approach_goal(self):
        """Send navigation goal to approach detected object."""
        if self.current_detection is None:
            return
        
        map_x = self.current_detection['map_x']
        map_y = self.current_detection['map_y']
        
        # Calculate safe approach point
        target_x, target_y = map_x, map_y
        
        if self.current_pose is not None:
            # Vector from robot to object
            robot_x = self.current_pose.position.x
            robot_y = self.current_pose.position.y
            
            dx = map_x - robot_x
            dy = map_y - robot_y
            dist = math.sqrt(dx**2 + dy**2)
            
            if dist > 0:
                # Calculate point 'stand_off_distance' away from object
                # We want to stop BEFORE the object, so we move along the vector from object towards robot
                # Target distance (stop stand_off_distance away)
                target_dist = max(0.0, dist - self.stand_off_distance)
                
                # Unit vector
                ux = dx / dist
                uy = dy / dist
                
                target_x = robot_x + ux * target_dist
                target_y = robot_y + uy * target_dist
                
                self.get_logger().info(f"Adjusted goal to {self.stand_off_distance}m from object")
        else:
            self.get_logger().warning("Current pose unknown, navigating to object center (RISKY)")
        
        # Nav2's costmaps will handle collision avoidance
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_pose_stamped(target_x, target_y, 0.0)
        
        self.get_logger().info(
            f"Approaching {self.current_detection['object_type']} at "
            f"({map_x:.2f}, {map_y:.2f})"
        )
        
        # Send goal
        send_goal_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.nav_feedback_callback
        )
        send_goal_future.add_done_callback(self.nav_goal_response_callback)
        
        self.nav_goal_active = True
    
    def create_pose_stamped(self, x, y, yaw):
        """
        Create a PoseStamped message in map frame.
        
        Args:
            x (float): X coordinate in map frame
            y (float): Y coordinate in map frame
            yaw (float): Yaw angle in radians
            
        Returns:
            PoseStamped: Pose message
        """
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        
        # Convert yaw to quaternion
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        return pose
    
    def nav_goal_response_callback(self, future):
        """Handle Nav2 goal acceptance response."""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error("Navigation goal rejected")
            self.nav_goal_active = False
            return
        
        self.current_goal_handle = goal_handle
        
        # Wait for result
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_result_callback)
    
    def nav_feedback_callback(self, feedback_msg):
        """Handle Nav2 navigation feedback."""
        # Optional: log progress or monitor navigation
        pass
    
    def nav_result_callback(self, future):
        """Handle Nav2 navigation result."""
        result = future.result()
        status = result.status
        
        self.nav_goal_active = False
        self.current_goal_handle = None
        
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Navigation goal succeeded")
            
            # If in APPROACH_OBJECT state, transition to REPORT_OBJECT
            if self.current_state == RobotState.APPROACH_OBJECT:
                self.transition_to_state(RobotState.REPORT_OBJECT)
                
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warning("Navigation goal canceled")
            
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error("Navigation goal aborted")
            
            # Return to EXPLORE state
            if self.current_state == RobotState.APPROACH_OBJECT:
                self.transition_to_state(RobotState.EXPLORE)
        else:
            self.get_logger().warning(f"Navigation goal ended with status: {status}")
    
    def cancel_navigation_goal(self):
        """Cancel the current navigation goal."""
        if self.current_goal_handle is not None:
            self.get_logger().info("Canceling navigation goal")
            cancel_future = self.current_goal_handle.cancel_goal_async()
            self.nav_goal_active = False
            self.current_goal_handle = None
    
    def transition_to_state(self, new_state):
        """
        Transition to a new state.
        
        Args:
            new_state (RobotState): Target state
        """
        if new_state == self.current_state:
            return
        
        self.get_logger().info(
            f"State transition: {self.current_state.name} → {new_state.name}"
        )
        
        # Handle state exit logic
        if self.current_state == RobotState.EXPLORE:
            # Cancel navigation if transitioning away from EXPLORE
            if new_state in [RobotState.APPROACH_OBJECT, RobotState.AVOID_OBSTACLE]:
                if self.nav_goal_active:
                    self.cancel_navigation_goal()
        
        # Update state
        self.current_state = new_state
    
    def is_duplicate_detection(self, object_type, map_x, map_y):
        """
        Check if detection is duplicate of previously detected object.
        
        Args:
            object_type (str): Type of object
            map_x (float): X coordinate
            map_y (float): Y coordinate
            
        Returns:
            bool: True if duplicate, False otherwise
        """
        for obj in self.detected_objects:
            if obj['object_type'] == object_type:
                dx = map_x - obj['map_x']
                dy = map_y - obj['map_y']
                distance = math.sqrt(dx**2 + dy**2)
                
                if distance < self.duplicate_threshold:
                    return True
        
        return False
    
    def check_mission_timeout(self):
        """Check if mission time limit has been exceeded."""
        if not self.mission_active:
            return
        
        elapsed = (self.get_clock().now() - self.mission_start_time).nanoseconds / 1e9
        
        if elapsed >= self.mission_timeout:
            self.get_logger().warning(
                f"╔════════════════════════════════════════════╗"
            )
            self.get_logger().warning(
                f"║ MISSION TIMEOUT: {elapsed:.1f}s / {self.mission_timeout:.1f}s     ║"
            )
            self.get_logger().warning(
                f"║ Objects found: {len(self.detected_objects):2d}                      ║"
            )
            self.get_logger().warning(
                f"╚════════════════════════════════════════════╝"
            )
            
            self.mission_active = False
            
            # Cancel any active navigation
            if self.nav_goal_active:
                self.cancel_navigation_goal()
            
            # Transition to IDLE
            self.transition_to_state(RobotState.IDLE)


def main(args=None):
    """Main entry point for explorer node."""
    rclpy.init(args=args)
    
    explorer_node = ExplorerNode()
    
    try:
        rclpy.spin(explorer_node)
    except KeyboardInterrupt:
        pass
    finally:
        explorer_node.get_logger().info("Shutting down explorer node")
        
        # Cancel any active navigation before shutdown
        if explorer_node.nav_goal_active:
            explorer_node.cancel_navigation_goal()
        
        explorer_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
