# Pallet Docking Package

A fully integrated autonomous docking system for ROS 2 that combines ICP-based pose detection with action-based docking control. This package seamlessly integrates with your existing pallet detection algorithm to enable end-to-end autonomous docking.

## Overview

The **pallet_docking** package provides a complete solution for autonomous docking of mobile robots to pallet-shaped targets. It consists of three main components:

1. **Dock Detection Node** (`dock_detect_node`) - Uses ICP-based point-to-line matching to detect and localize the dock in the robot's lidar frame
2. **Docking Action Server** (`pallet_dock_action_server`) - Coordinates the docking approach with safety checks and retry logic
3. **Auxiliary Control Nodes** - Optional MPC planner for smooth trajectory tracking

## Architecture

### System Flow

```
Lidar Scan → Dock Detection (ICP) → Dock TF Frame
                                         ↓
                        Robot State + Dock Pose
                                         ↓
                        Docking Action Server
                                         ↓
                    Pre-orientation Phase
                                         ↓
                    Main Docking Approach
                                         ↓
                        Dock Reached / Failed
```

### Component Details

#### 1. Dock Detection Node
- **Algorithm**: Point-to-Line ICP matching against an L-shaped template
- **Input**: `/scan` (LaserScan) + Robot TF frames
- **Output**: `dock` frame published via TF2
- **Robustness Features**:
  - Exponential moving average filtering
  - Jump detection and outlier rejection
  - Cropping of scan data for efficiency
  - Configurable matching thresholds

#### 2. Docking Action Server
- **Interface**: ROS 2 Actions (`PalletDock` and `PalletUndock`)
- **Phases**:
  - **Initialization**: Waits for dock detection
  - **Pre-orientation**: Rotates to face the dock
  - **Approach**: Forwards with lateral and angular corrections
  - **Dock Detection**: Verifies successful docking with distance/angle thresholds
  - **Abort & Retry**: Implements backup and retry logic on poor approaches
- **Safety Features**:
  - Timeout protection (120 seconds)
  - Approach quality validation
  - Configurable retry attempts
  - Emergency stop capability

#### 3. Optional MPC Planner
- Generates smooth SE(2) trajectories
- Implements receding-horizon model predictive control
- Available for advanced trajectory tracking scenarios

## Prerequisites

### Software Requirements
- ROS 2 (Humble or Foxy)
- Ubuntu 20.04 or 22.04

### Hardware Requirements
- Mobile robot with differential drive
- 2D Lidar (180° or 270° minimum)
- Odometry source (wheel encoders or IMU)

### Robot Setup
- Nav2 stack configured
- TF tree properly established: `map → odom → base_link`
- Lidar publishing on `/scan` topic

## Installation

1. **Clone the package**:
   ```bash
   cd ~/your_ws/src
   git clone <repository> pallet_docking
   ```

2. **Install dependencies**:
   ```bash
   cd ~/your_ws
   rosdep install --from-paths src --ignore-src -r -y
   ```

3. **Build the package**:
   ```bash
   cd ~/your_ws
   colcon build --packages-select pallet_docking
   source install/setup.bash
   ```

## Configuration

### Dock Detection Parameters

Edit `config/pallet_docking.yaml` to configure the detection:

```yaml
dock_detection:
  gap: 1.0                    # Distance between L-legs (meters)
  leg_len: 0.8                # Length of each leg (meters)
  step: 0.05                  # Template discretization
  max_corr_dist: 0.30         # Max correspondence distance
  min_matches: 10             # Minimum point matches required
  rmse_max: 0.12              # Maximum RMSE for valid fit
```

### Docking Server Parameters

```yaml
docking_server:
  docked_distance_threshold: 0.20    # Dock success distance (m)
  docked_angular_threshold: 0.15     # Dock success angle (rad)
  abort_distance: 0.40               # Distance to check approach quality
  abort_angle: 0.10                  # Max angle before aborting
  retries: 5                         # Number of retry attempts
```

## Usage

### Quick Start

1. **Launch the complete docking system** (with automatic docking):
   ```bash
   ros2 launch pallet_docking pallet_dock_with_client.py
   ```
   This will:
   - Start dock detection
   - Start docking action server
   - Automatically send a docking goal after 3 seconds
   - Robot will begin autonomous docking approach

2. **Launch system without automatic goal** (for manual control):
   ```bash
   ros2 launch pallet_docking pallet_dock_launch.py
   ```
   Then send a docking goal in another terminal:
   ```bash
   ros2 action send_goal /PalletDock pallet_docking/action/Dock '{dock_id: "main_dock"}' --feedback
   ```

### Launch Configurations

#### Full Docking System (Manual Control)
```bash
ros2 launch pallet_docking pallet_dock_launch.py
```
Launches both detection and docking action server. Send goals manually.

#### Detection Only
```bash
ros2 launch pallet_docking pallet_dock_detection_only.py
```
Useful for tuning detection parameters or running docking server elsewhere.

#### Action Server Only
```bash
ros2 launch pallet_docking pallet_dock_action_server.py
```
For systems where detection runs on a different machine.

### Advanced Usage

#### Custom Dock Shape
Modify the template parameters in the detection node:

```bash
ros2 launch pallet_docking pallet_dock_detection_only.py \
  gap:=1.2 \
  leg_len:=1.0 \
  step:=0.03
```

#### MPC-based Smooth Docking
For precise docking with smooth trajectories:

```bash
# Terminal 1: Detection
ros2 launch pallet_docking pallet_dock_detection_only.py

# Terminal 2: MPC Planner (replaces simple approach)
ros2 run pallet_docking dock_mpc_planner_node --ros-args \
  -p use_tf:=true \
  -p base_frame:=base_link \
  -p dock_frame:=dock \
  -p v_max:=0.35 \
  -p w_max:=1.2

# Terminal 3: Docking action server
ros2 launch pallet_docking pallet_dock_action_server.py
```

#### Undocking
```bash
ros2 action send_goal PalletUndock pallet_docking/action/Undock "{rotate_in_place: true}"
```

## Topics and Services

### Published Topics
- `/cmd_vel` (geometry_msgs/Twist) - Velocity commands to robot
- `/dock_debug/cropped_points` (visualization_msgs/Marker) - Debug visualization
- `/dock_debug/template_in_scan` (visualization_msgs/Marker) - Template overlay
- `/dock_debug/correspondences` (visualization_msgs/Marker) - ICP correspondences
- `/dock_mpc/debug_path` (visualization_msgs/Marker) - Reference trajectory (MPC mode)
- `/dock_mpc/debug_pred` (visualization_msgs/Marker) - Predicted trajectory (MPC mode)

### Subscribed Topics
- `/scan` (sensor_msgs/LaserScan) - Lidar scans
- `/tf` (tf2_msgs/TFMessage) - Robot transforms

### Actions
- `PalletDock` - Main docking action
  - **Goal**: dock_id, optional dock_pose
  - **Feedback**: Current dock_pose, command velocity
  - **Result**: docked (bool)

- `PalletUndock` - Undocking action
  - **Goal**: rotate_in_place (bool)
  - **Feedback**: command velocity
  - **Result**: undocked (bool)

## Troubleshooting

### Dock Not Detected
1. **Check laser range**: Ensure dock is within `crop_rmin` to `crop_rmax`
2. **Verify template shape**: Confirm dock matches L-shaped design
3. **Tune RMSE threshold**: Increase `rmse_max` if detection is too strict
4. **Enable debug markers**: Set `debug_markers: true` to visualize in RViz

### Poor Docking Approach
1. **Check dock yaw alignment**: Debug output shows rotation needed
2. **Verify robot odometry**: Poor odometry causes lateral drift
3. **Tune abort thresholds**: Adjust `abort_angle` and `y_abort_threshold`
4. **Reduce forward speed**: Lower `v_max` in action server launch

### Action Timeout
1. **Increase dock detection time**: Allow more time for initial detection
2. **Check network delays**: Ensure sufficient bandwidth for TF updates
3. **Extend timeout duration**: Modify timeout in docking server initialization

## Development Notes

### Adding Custom Approach Logic
Edit the `execute()` function in `pallet_dock_action_server.cpp`:

```cpp
// In the main docking approach loop
// Replace simple proportional control with your algorithm
geometry_msgs::msg::Twist cmd;
cmd.linear.x = 0.15;
cmd.angular.z = 0.5 * dock_yaw;
cmd.linear.y = 0.1 * dock_y;
pub_cmd_->publish(cmd);
```

### Integrating with Nav2
For higher-level navigation:

1. Use Nav2's behavior tree to call docking action
2. Create recovery behavior that triggers undocking on failure
3. Integrate dock station as dynamic obstacle in costmap

### Performance Tuning

| Parameter | Effect | Typical Range |
|-----------|--------|---------------|
| `max_icp_iters` | ICP convergence quality | 20-50 |
| `ema_alpha` | Detection smoothness | 0.1-0.5 |
| `v_max` | Forward speed | 0.2-0.5 m/s |
| `opt_iters` (MPC) | Trajectory smoothness | 4-8 |

## File Structure

```
pallet_docking/
├── action/
│   ├── Dock.action          # Docking action definition
│   └── Undock.action        # Undocking action definition
├── config/
│   └── pallet_docking.yaml  # Configuration file
├── include/
│   └── pallet_docking/
│       └── pallet_dock.h    # Header file
├── launch/
│   ├── pallet_dock_launch.py                # Full system
│   ├── pallet_dock_detection_only.py        # Detection only
│   └── pallet_dock_action_server.py         # Server only
├── src/
│   ├── detect_icp_node.cpp                  # Dock detection
│   ├── dock_mpc_planner_node.cpp            # Optional MPC
│   └── pallet_dock_action_server.cpp        # Docking server
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Contributing

To extend or modify this package:

1. **Dock detection improvements**: Enhance ICP matching in `detect_icp_node.cpp`
2. **Better approach control**: Implement advanced controllers in action server
3. **Multi-dock support**: Add dock ID-based pose lookup
4. **Charging detection**: Integrate power connector sensing

## References

- **ICP Algorithm**: Besl & McKay (1992) - "A Method for Registration of 3-D Shapes"
- **ROS 2 Actions**: https://docs.ros.org/en/humble/Concepts/Basic/About-Actions.html
- **Fetch Robotics AutoDock**: https://github.com/fetchrobotics/fetch_open_auto_dock

## License

Apache License 2.0

## Support

For issues, questions, or suggestions:
- Check existing documentation
- Review debug outputs with `debug_markers: true`
- Verify robot tf_tree: `ros2 run tf2_tools view_frames.py`
- Inspect launch parameters: `ros2 param list`

---

**Last Updated**: January 2026  
**Version**: 0.1.0  
**ROS 2 Compatibility**: Humble, Foxy
