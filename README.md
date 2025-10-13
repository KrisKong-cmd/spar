# spar_node

**S**implified **P**X4 **A**utopilot for **R**esearch - Mid-level navigation interface for PX4 and ROS.

## Overview

SPAR provides a high-level action-based interface for autonomous flight control with PX4 autopilots. It abstracts low-level MAVROS commands into simple actions (TAKEOFF, GOTO, LAND) with convergence checking and status feedback. Perfect for research and development of autonomous UAV behaviors.

### Key Features

- **Action-Based Interface**: Simple goal-based control (not raw setpoints)
- **Automatic Convergence**: Waits for position/yaw accuracy before completing
- **Safety Checks**: Only active when armed and in OFFBOARD mode
- **MAVROS Integration**: Seamless PX4 communication
- **Multiple Motion Types**: Takeoff, land, goto waypoint
- **Flexible Configuration**: Speed, accuracy, and behavior parameters

---

## Installation

### Prerequisites

```bash
# MAVROS (required)
sudo apt install ros-noetic-mavros ros-noetic-mavros-extras

# GeographicLib datasets
wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh
chmod +x install_geographiclib_datasets.sh
sudo ./install_geographiclib_datasets.sh
```

### Dependencies

**ROS Packages**:
- `mavros`
- `mavros_msgs`
- `actionlib`
- `geometry_msgs`

### Build

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

---

## Package Structure

```
spar/
├── spar_node/
│   ├── src/spar_node.cpp          # Main SPAR node
│   ├── launch/
│   │   ├── spar.launch            # Standalone SPAR
│   │   ├── spar_mavros.launch     # SPAR + MAVROS
│   │   ├── spar_uavasr.launch     # SPAR + UAVASR simulator
│   │   └── spar_uavusr.launch     # SPAR + UAVUSR simulator
│   └── scripts/
│       ├── takeoff                # Takeoff action example
│       ├── land                   # Land action example
│       ├── goto                   # Goto waypoint example
│       ├── demo_wp                # Multi-waypoint demo
│       ├── demo_wp_roi            # Waypoint + ROI diversion
│       ├── takeoff_wp_roi_bread_DG  # Enhanced sparse path planning mission
│       └── aruco_landing.py       # ArUco precision landing
└── spar_msgs/
    ├── action/
    │   └── FlightMotion.action    # Main flight action definition
    └── msg/
        └── ...                     # Custom message types
```

---

## Quick Start

### Launch SPAR Standalone

```bash
roslaunch spar_node spar.launch
```

### Launch SPAR + MAVROS

```bash
roslaunch spar_node spar_mavros.launch
```

### Launch with Simulator

```bash
# With UAVASR emulator
roslaunch spar_node spar_uavasr.launch

# With UAVUSR emulator
roslaunch spar_node spar_uavusr.launch
```

---

## ROS Interface

### Action Server

#### ~/flight

**Type**: `spar_msgs/FlightMotionAction`

**Purpose**: Execute flight motions with automatic convergence checking.

**Availability**: Only when UAV is **armed** and in **OFFBOARD** mode.

#### FlightMotionGoal

| Field | Type | Description |
|-------|------|-------------|
| `motion` | `uint8` | Motion type (TAKEOFF, GOTO, LAND) |
| `position` | `Point` | Target position (x, y, z) in meters |
| `yaw` | `float32` | Target yaw in radians |
| `velocity_vertical` | `float32` | Vertical speed (m/s) |
| `velocity_horizontal` | `float32` | Horizontal speed (m/s) |
| `yawrate` | `float32` | Yaw rotation rate (rad/s) |
| `wait_for_convergence` | `bool` | Wait for position accuracy |
| `position_radius` | `float32` | Position threshold (m) |
| `yaw_range` | `float32` | Yaw threshold (rad) |

#### Motion Types

| Constant | Value | Description |
|----------|-------|-------------|
| `MOTION_STOP` | 0 | Hold current position |
| `MOTION_GOTO` | 1 | Fly to waypoint |
| `MOTION_TAKEOFF` | 2 | Takeoff to altitude |
| `MOTION_LAND` | 3 | Land at current XY |

#### FlightMotionResult

| Field | Type | Description |
|-------|------|-------------|
| `success` | `bool` | Action completed successfully |
| `message` | `string` | Status or error message |

#### FlightMotionFeedback

| Field | Type | Description |
|-------|------|-------------|
| `current_position` | `Point` | Current UAV position |
| `distance_to_goal` | `float32` | Remaining distance (m) |
| `yaw_error` | `float32` | Remaining yaw error (rad) |

---

### Subscribed Topics

#### /spar/mav_state

**Type**: `mavros_msgs/State`

**Description**: Flight controller state (armed, mode, connected).

**Required**: Yes (action unavailable without valid state)

**Typical Source**: `/mavros/state`

#### /spar/pose

**Type**: `geometry_msgs/PoseStamped`

**Description**: Current UAV position and orientation.

**Required**: Yes (for position control)

**Typical Sources**:
- `/mavros/local_position/pose` (EKF2 estimate)
- `/vicon/<uav_name>/pose` (motion capture)

---

### Published Topics

#### /spar/setpoint

**Type**: `mavros_msgs/PositionTarget`

**Description**: Position/velocity setpoints for flight controller.

**Frame**: `LOCAL_NED` or configured frame

**Rate**: 20 Hz (configurable)

**Typical Destination**: `/mavros/setpoint_raw/local`

---

## Configuration

### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `update_rate` | double | `20.0` | Setpoint publishing rate (Hz) |
| `frame_id` | string | `map` | Reference frame for positions |
| `safety_timeout` | double | `2.0` | Max time without pose updates (s) |

### Topic Remapping

Configure in launch file:

```xml
<node name="spar" pkg="spar_node" type="spar_node">
    <!-- Remap to MAVROS topics -->
    <remap from="~/mav_state" to="mavros/state"/>
    <remap from="~/pose" to="mavros/local_position/pose"/>
    <remap from="~/setpoint" to="mavros/setpoint_raw/local"/>
</node>
```

---

## Usage Examples

### Python Action Client

```python
#!/usr/bin/env python3
import rospy
import actionlib
from spar_msgs.msg import FlightMotionAction, FlightMotionGoal

rospy.init_node('flight_client')

# Create action client
client = actionlib.SimpleActionClient('spar/flight', FlightMotionAction)
client.wait_for_server()

# Create goal
goal = FlightMotionGoal()
goal.motion = FlightMotionGoal.MOTION_TAKEOFF
goal.position.z = 2.0  # Takeoff to 2m
goal.velocity_vertical = 0.5
goal.wait_for_convergence = True
goal.position_radius = 0.1
goal.yaw_range = 0.2

# Send goal
client.send_goal(goal)
client.wait_for_result()

if client.get_state() == actionlib.GoalStatus.SUCCEEDED:
    print("Takeoff complete!")
else:
    print("Takeoff failed")
```

### C++ Action Client

```cpp
#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <spar_msgs/FlightMotionAction.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "flight_client");

    actionlib::SimpleActionClient<spar_msgs/FlightMotionAction> client("spar/flight", true);
    client.waitForServer();

    spar_msgs::FlightMotionGoal goal;
    goal.motion = spar_msgs::FlightMotionGoal::MOTION_GOTO;
    goal.position.x = 1.0;
    goal.position.y = 2.0;
    goal.position.z = 2.0;
    goal.yaw = 0.0;
    goal.velocity_horizontal = 0.5;
    goal.wait_for_convergence = true;
    goal.position_radius = 0.15;

    client.sendGoal(goal);
    client.waitForResult();

    if(client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
        ROS_INFO("Waypoint reached!");
    }

    return 0;
}
```

---

## Example Scripts

### takeoff

**Purpose**: Simple takeoff to specified altitude.

**Usage**:
```bash
rosrun spar_node takeoff

# Custom altitude
rosrun spar_node takeoff _height:=3.0

# Custom speed
rosrun spar_node takeoff _height:=2.0 _speed:=0.3
```

**Parameters**:
- `~height`: Takeoff altitude (m), default 2.0
- `~speed`: Vertical speed (m/s), default 0.5

---

### land

**Purpose**: Land at current XY position.

**Usage**:
```bash
rosrun spar_node land

# Custom speed
rosrun spar_node land _speed:=0.2
```

**Parameters**:
- `~speed`: Descent speed (m/s), default 0.3

---

### goto

**Purpose**: Fly to specified waypoint.

**Usage**:
```bash
# Goto position (x, y, z, yaw)
rosrun spar_node goto --pos 1.0 2.0 2.5 0.0

# With custom speed
rosrun spar_node goto --pos 1.0 2.0 2.5 0.0 --speed 0.8

# Help
rosrun spar_node goto --help
```

**Arguments**:
- `--pos X Y Z YAW`: Target position and yaw
- `--speed SPEED`: Movement speed (m/s)
- `--accuracy POS YAW`: Position and yaw accuracy

---

### demo_wp

**Purpose**: Fly preset 4-waypoint square pattern.

**Usage**:
```bash
rosrun spar_node demo_wp

# Custom parameters
rosrun spar_node demo_wp _speed:=0.6 _accuracy:=0.2
```

**Parameters**:
- `~speed`: Flight speed (m/s), default 0.5
- `~accuracy`: Position accuracy (m), default 0.15
- `~altitude`: Flight altitude (m), default 2.0

**Pattern**: Square at 2m altitude

---

### demo_wp_roi

**Purpose**: Waypoint mission with ROI diversion capability.

**Usage**:
```bash
rosrun spar_node demo_wp_roi
```

**Features**:
- Flies 4-waypoint pattern
- Listens for ROI on `~/roi` topic
- Diverts to inspect ROI
- Returns to mission

**Subscribed Topics**:
- `~/roi` (`geometry_msgs/PoseStamped`): Region of Interest location

---

### takeoff_wp_roi_bread_DG

**Purpose**: Enhanced mission with sparse path planning, ML detection, payload drop.

**See**: Main workspace README for detailed documentation.

**Usage**:
```bash
rosrun spar_node takeoff_wp_roi_bread_DG
```

**Features**:
- Lawnmower survey pattern
- Breadcrumb path planning
- Sparse/dense path selection
- YOLO object detection integration
- Automatic ROI inspection
- Payload drop capability
- Detection threshold system

---

### aruco_landing.py

**Purpose**: Autonomous precision landing on ArUco markers.

**See**: depthai_publisher README for detailed documentation.

**Usage**:
```bash
# Service call to start
rosservice call /aruco_landing/start "marker_id: 0"
```

**Features**:
- Visual servoing control
- Obstacle avoidance approach
- Multi-phase landing (approach, center, descend)
- Marker tracking with timeout

---

## Flight Modes and States

### When SPAR is Available

The `~/flight` action is **only available** when:
1. **Armed**: UAV motors are armed
2. **OFFBOARD**: UAV is in OFFBOARD flight mode

This ensures safe operation - SPAR won't accept goals unless ready to fly.

### Using wait_for_server()

```python
client = actionlib.SimpleActionClient('spar/flight', FlightMotionAction)

# This will block until UAV is armed and in OFFBOARD
client.wait_for_server()
print("SPAR is ready - UAV is armed and in OFFBOARD!")

# Now safe to send goals
client.send_goal(goal)
```

### Handling Mode Changes

If the UAV switches out of OFFBOARD or disarms during a flight action:
- Current goal is **automatically cancelled**
- Action returns with **PREEMPTED** state
- You must handle this in your code

```python
client.send_goal(goal)
client.wait_for_result()

state = client.get_state()
if state == actionlib.GoalStatus.SUCCEEDED:
    print("Goal completed!")
elif state == actionlib.GoalStatus.PREEMPTED:
    print("Goal cancelled - mode changed or disarmed")
```

---

## Integration with Control System

### Complete Startup Sequence

```bash
# Terminal 1: MAVROS
roslaunch mavros px4.launch fcu_url:=/dev/ttyUSB0:921600

# Terminal 2: SPAR
roslaunch spar_node spar_mavros.launch

# Terminal 3: Check status
rostopic echo /mavros/state

# Terminal 4: Arm and switch to OFFBOARD (via RC or QGroundControl)

# Terminal 5: Run mission
rosrun spar_node demo_wp
```

### With Complete LeDrone System

```bash
# Terminal 1: Flight control (includes MAVROS + SPAR)
roslaunch ~/catkin_ws/launch/control.launch

# Terminal 2: Vision system
roslaunch depthai_publisher aruco_navigation.launch

# Terminal 3: Mission (SPAR client)
rosrun spar_node takeoff_wp_roi_bread_DG
```

---

## Troubleshooting

### Action Server Not Available

**Problem**: `wait_for_server()` never returns

**Causes**:
1. SPAR node not running
2. UAV not armed
3. UAV not in OFFBOARD mode

**Solutions**:
```bash
# Check SPAR node
rosnode list | grep spar

# Check topics
rostopic list | grep spar

# Check MAVLink connection
rostopic echo /mavros/state

# Check arming
# state.armed should be True

# Check mode
# state.mode should be "OFFBOARD"
```

### Goal Immediately Cancelled

**Problem**: Goal returns PREEMPTED immediately

**Cause**: UAV switched out of OFFBOARD or disarmed

**Solution**: Ensure UAV stays in OFFBOARD mode during mission

### Not Converging to Waypoint

**Problem**: Action never completes, stays active indefinitely

**Causes**:
1. Position accuracy threshold too strict
2. UAV oscillating around target
3. Wind or disturbances

**Solutions**:
```bash
# Increase accuracy thresholds
goal.position_radius = 0.2  # Instead of 0.1
goal.yaw_range = 0.3  # Instead of 0.15

# Disable convergence wait for testing
goal.wait_for_convergence = False
```

### Setpoints Not Reaching PX4

**Problem**: UAV doesn't respond to commands

**Checks**:
```bash
# Check setpoint publishing
rostopic hz /spar/setpoint

# Check MAVROS connection
rostopic hz /mavros/state

# Check pose input
rostopic hz /spar/pose

# Verify topic remapping in launch file
```

---

## Advanced Configuration

### Custom Update Rate

Higher rate = smoother control, more CPU usage

```xml
<node name="spar" pkg="spar_node" type="spar_node">
    <param name="update_rate" value="50.0" />
</node>
```

**Recommendations**:
- Minimum: 10 Hz
- Standard: 20 Hz
- High-performance: 50 Hz

### Custom Reference Frame

```xml
<node name="spar" pkg="spar_node" type="spar_node">
    <param name="frame_id" value="vicon" />
</node>
```

Match this to your localization frame:
- `map`: Generic world frame
- `vicon`: Motion capture frame
- `odom`: Odometry frame

---

## Performance

### CPU Usage

Typical on Raspberry Pi 4:
- SPAR node: 1-2% CPU
- Update rate impact: ~0.02% per Hz

### Latency

Typical control loop latency:
- Pose → SPAR → Setpoint: 10-20ms @ 20Hz
- End-to-end (with MAVROS): 50-100ms

### Accuracy

Typical convergence accuracy:
- Position: 5-15cm (depends on threshold)
- Yaw: 5-15° (depends on threshold)
- Limited by EKF2 accuracy and tuning

---

## Safety Guidelines

### Pre-Flight Checks
- [ ] SPAR node running without errors
- [ ] MAVROS connected (`/mavros/state` publishing)
- [ ] Pose data valid (`/spar/pose` publishing)
- [ ] Setpoints publishing (`/spar/setpoint` at 20Hz)
- [ ] RC transmitter connected for manual override
- [ ] Flight area clear

### During Flight
- Keep UAV in visual line of sight
- Monitor console for errors
- Ready to switch to manual mode
- Watch battery voltage

### Emergency Procedures
- **Lost control**: Switch to STABILIZE on RC
- **Software crash**: Immediately switch to manual
- **Unexpected behavior**: Land and investigate logs

---

## Development

### Creating Custom Flight Scripts

Template:

```python
#!/usr/bin/env python3
import rospy
import actionlib
from spar_msgs.msg import FlightMotionAction, FlightMotionGoal

def my_mission():
    rospy.init_node('my_mission')

    client = actionlib.SimpleActionClient('spar/flight', FlightMotionAction)
    rospy.loginfo("Waiting for SPAR...")
    client.wait_for_server()

    # Your mission code here
    # ...

if __name__ == '__main__':
    try:
        my_mission()
    except rospy.ROSInterruptException:
        pass
```

### Adding New Motion Types

1. Edit `spar_msgs/action/FlightMotion.action`
2. Add new constant for motion type
3. Implement in `spar_node.cpp`
4. Rebuild: `catkin_make`

---

## Credits

Developed by QUTAS (QUT Aerospace Systems) for simplified PX4 control.

Original repository: https://github.com/qutas/spar

---

## License

See LICENSE file in package directory.

---

## Support

For issues:
1. Check ROS logs: `~/.ros/log/latest/spar*`
2. Verify MAVROS connection: `rostopic echo /mavros/state`
3. Check SPAR topics: `rostopic list | grep spar`
4. Enable debug output: `output="screen"` in launch file

---

**Package Maintainer**: QUTAS Lab @ QUT
**Modified By**: LeDrone Team
**Last Updated**: 2025
**ROS Version**: Noetic
**Tested On**: Ubuntu 20.04, PX4 v1.12+
