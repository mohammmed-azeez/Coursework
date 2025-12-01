# COMP4034 Autonomous Mobile Robotics Coursework
## Treasure Hunt - Object Detection and Navigation System

**Author:** COMP4034 Student  
**Institution:** University of Nottingham  
**Platform:** ROS2 Humble | TurtleBot3 Burger  
**Environment:** Ubuntu 22.04 | Gazebo | Nav2

---

## Project Overview

This package implements an autonomous TurtleBot3 system that navigates through a known environment to detect and localize two types of objects:
- **Red Fire Hydrants**
- **Green Trash Bins (FIRST 2015 bins)**

The robot autonomously:
1. Navigates using Nav2 + AMCL localization
2. Explores efficiently using waypoint-based strategy
3. Detects objects using HSV color filtering and depth sensing
4. Avoids static/dynamic obstacles
5. Publishes RViz markers at detected object locations
6. Completes the mission within 5 minutes

---

## Package Structure

```
comp4034_cwk/
├── comp4034_cwk/              # Main package directory
│   ├── __init__.py
│   ├── perception_node.py     # Vision and object detection
│   ├── explorer_node.py       # Navigation and behavior control
│   ├── marker_publisher.py    # RViz visualization
│   └── utils/                 # Utility modules
│       ├── __init__.py
│       ├── camera_utils.py    # Camera intrinsics and projections
│       ├── vision_utils.py    # HSV filtering and contour detection
│       └── transform_utils.py # TF2 coordinate transformations
├── launch/
│   └── cwk.launch.py          # Main launch file
├── config/
│   ├── nav2_params.yaml       # Nav2 navigation parameters
│   ├── amcl.yaml              # AMCL localization parameters
│   └── waypoints.yaml         # Exploration waypoint list
├── rviz/
│   └── cwk_config.rviz        # RViz visualization config
├── resource/
│   └── comp4034_cwk           # ament resource marker
├── package.xml                # ROS2 package manifest
├── setup.py                   # Python package setup
└── README.md                  # This file
```

---

## System Architecture

### **Three Primary Nodes:**

#### 1. **Perception Node** (`perception_node.py`)
- Subscribes to camera image and depth streams
- Performs HSV color-based object detection
- Converts pixel coordinates to map frame using TF2
- Publishes detected object information

#### 2. **Explorer Node** (`explorer_node.py`)
- Implements state machine behavior
- Manages waypoint-based exploration
- Interfaces with Nav2 for autonomous navigation
- Monitors LaserScan for collision avoidance
- Coordinates responses to object detections

#### 3. **Marker Publisher** (`marker_publisher.py`)
- Publishes RViz visualization markers
- Displays detected objects with appropriate colors
- Adds text labels and unique IDs

---

## Dependencies

All dependencies are specified in `package.xml`:

- **ROS2 Core:** `rclpy`, `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `visualization_msgs`
- **Navigation:** `nav2_msgs`, `nav2_simple_commander`
- **Vision:** `cv_bridge`, `image_transport`
- **Transforms:** `tf2_ros`, `tf2_geometry_msgs`
- **Launch:** `launch`, `launch_ros`

External Python dependencies:
- OpenCV (`cv2`)
- NumPy

---

## Installation

### 1. Clone Repository into ROS2 Workspace

```bash
cd ~/ros2_ws/src
git clone <repository-url> comp4034_cwk
```

### 2. Install Dependencies

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

### 3. Build Package

```bash
cd ~/ros2_ws
colcon build --packages-select comp4034_cwk
source install/setup.bash
```

---

## Usage

### Launch the Complete System

```bash
ros2 launch comp4034_cwk cwk.launch.py
```

This single command launches:
- Map server
- AMCL localization
- Nav2 navigation stack
- Perception node
- Explorer node
- Marker publisher

---

## Configuration

### Waypoints (`config/waypoints.yaml`)
Define exploration waypoints as a list of (x, y, theta) poses in the map frame.

### Nav2 Parameters (`config/nav2_params.yaml`)
Customize controller, planner, and costmap settings for TurtleBot3.

### AMCL Parameters (`config/amcl.yaml`)
Tune localization particle filter settings.

---

## Vision Detection Specifications

### Red Fire Hydrant (HSV Ranges)
```python
# Range 1
low1 = (0, 120, 70)
high1 = (10, 255, 255)

# Range 2
low2 = (170, 120, 70)
high2 = (180, 255, 255)
```

### Green Trash Bin (HSV Range)
```python
low = (40, 40, 40)
high = (90, 255, 255)
```

### Depth Filtering
- Minimum depth: 0.2 m
- Maximum depth: 4.0 m

---

## Development Status

### ✅ Module 1: Package Skeleton (COMPLETE)
- Package structure created
- All configuration placeholders in place
- Ready for implementation

### ⏳ Module 2: Perception Node (PENDING)
### ⏳ Module 3: Explorer Node (PENDING)
### ⏳ Module 4: Marker Publisher (PENDING)
### ⏳ Module 5: Configuration & Launch (PENDING)

---

## Testing

After complete implementation, test individual nodes:

```bash
# Test perception
ros2 run comp4034_cwk perception_node

# Test explorer
ros2 run comp4034_cwk explorer_node

# Test marker publisher
ros2 run comp4034_cwk marker_publisher
```

---

## Notes for Linux Deployment

This package was developed on Windows but follows strict Linux conventions:
- All paths use forward slashes
- Launch files use ROS2 Humble syntax
- Dependencies match Ubuntu 22.04 package names
- No Windows-specific code or configurations

When deployed on Linux:
1. Clone to `~/ros2_ws/src/`
2. Run `colcon build`
3. Execute immediately - no modifications needed

---

## License

Apache-2.0

---

## Support

For issues or questions regarding this coursework implementation, refer to the COMP4034 course materials or contact the module instructor.
