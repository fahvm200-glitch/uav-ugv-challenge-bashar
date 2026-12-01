
# UAV–UGV Tracking and Landing Assistance

A ROS 2 Humble mission package for a PX4-controlled UAV operating in a simulated environment. The system implements UAV startup, takeoff, search, UGV tracking, stale-pose handling, goal assistance, landing, and disarming logic.

## 1. Project Overview

This project was developed as a Research Engineer take-home challenge.

The main objectives are:

- Start the UAV safely using PX4 Offboard control.
- Take off to a configurable altitude.
- Search for and track a UGV.
- Maintain a configurable tracking distance.
- Detect stale UGV position information and enter HOLD.
- Resume mission operation when valid position information returns.
- Respond to a goal event and initiate landing assistance.
- Request PX4 native landing and disarm after landing confirmation.

**Important scope note:** The current simulation uses a stationary UGV at approximately Gazebo position (3.0, 0.0). Dynamic UGV motion and live pose-dropout recovery have not yet been demonstrated in the recorded mission run.

## 2. Technology Stack

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- PX4 Autopilot SITL
- Gazebo simulation
- PX4 ROS 2 interface (`px4_msgs`)
- Micro XRCE-DDS communication
- ROS–Gazebo bridge


## 3. Prerequisites

Before building the package, make sure the following are installed and configured:

- ROS 2 Humble
- PX4 Autopilot and Gazebo SITL
- `px4_msgs` built in the ROS 2 workspace
- Micro XRCE-DDS Agent
- ROS–Gazebo bridge
- Python 3 and colcon

The PX4 simulator and communication services must be running separately before starting the mission.

## 4. Build Instructions

Open a terminal and run:

```bash
cd ~/uav-ugv-challenge-bashar/ros2_ws

source /opt/ros/humble/setup.bash

colcon build --packages-select uav_ugv_tracker --symlink-install
```

After a successful build, source the workspace:

```bash
source install/setup.bash
```

## 5. Launch the Mission

Make sure PX4 SITL, Gazebo, the Micro XRCE-DDS Agent, and the required ROS–Gazebo bridge are running.

Then open a terminal and execute:

```bash
cd ~/uav-ugv-challenge-bashar/ros2_ws

source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch uav_ugv_tracker mission.launch.py
```

The launch file starts:

- `mission_controller`
- `ugv_goal_detector`


## 6. Mission Architecture

The mission controller implements the following high-level states:

1. TAKEOFF – Climb to the configured operating altitude.
2. SEARCH – Search for valid UGV position information.
3. TRACK – Track the UGV while maintaining the required separation.
4. HOLD – Hold position when the UGV pose becomes stale.
5. ASSIST – Approach the configured goal or landing-assistance point.
6. LAND – Request PX4 native landing and monitor landing status.
7. DONE – Complete the mission after the disarm sequence.

### Mission Flow

TAKEOFF → SEARCH → TRACK → ASSIST → LAND → DONE

If the UGV pose becomes stale during tracking, the controller can enter HOLD and resume tracking when valid position information is available.

## 7. Configurable Parameters

The launch file provides the following parameters:

| Parameter | Default | Description |
|---|---:|---|
| `hover_altitude` | 5.0 m | UAV operating altitude |
| `tracking_tolerance` | 2.0 m | Tracking distance tolerance |
| `pose_timeout` | 1.0 s | UGV pose freshness timeout |
| `assist_altitude` | 1.5 m | Landing-assistance altitude |
| `search_radius` | 2.0 m | Search radius |
| `gazebo_origin_x` | 0.0 m | Gazebo X origin |
| `gazebo_origin_y` | 0.0 m | Gazebo Y origin |

The goal detector uses a default goal position of (3.0, 0.0) with a tolerance of 0.30 m.

## 8. Coordinate Frames

Gazebo uses an ENU-style horizontal convention, while PX4 local position uses NED.

The coordinate conversion is handled in:

`uav_ugv_tracker/coordinate_frames.py`

The tested conversion maps Gazebo Y to PX4 North and Gazebo X to PX4 East. The current simulation uses zero horizontal origin offsets for the UGV target conversion.

For deployment in a different simulation or real environment, the coordinate origins and frame alignment must be calibrated again.


## 9. Running the Tests

From the ROS 2 workspace:

```bash
cd ~/uav-ugv-challenge-bashar/ros2_ws

source /opt/ros/humble/setup.bash

colcon test --packages-select uav_ugv_tracker

colcon test-result --verbose
```

### Verified Test Result

The package test suite completed successfully:

**37 tests, 0 errors, 0 failures, 0 skipped.**

## 10. Mission Evidence

The recorded simulation mission demonstrated:

- PX4 Offboard startup and arming.
- UAV takeoff and transition into SEARCH.
- Transition from SEARCH to TRACK.
- Reduction of UAV–UGV separation toward the configured tracking tolerance.
- Goal detection and transition into ASSIST.
- Transition into LAND.
- PX4 acceptance and confirmation of the native AUTO.LAND request.
- Landing confirmation, disarm acknowledgement, and transition to DONE.

The primary mission log is:

`submission_evidence/mission_log_tracking_landing_20261201.csv`

This log is provided as supporting evidence of the recorded simulation run.

## 11. Current Limitations

The following items require further testing or development:

- The UGV is stationary in the demonstrated simulation.
- Dynamic UGV motion has not been demonstrated.
- Live UGV pose-dropout and recovery behaviour have not yet been verified in a simulation test.
- Landing accuracy relative to the UGV has not been quantitatively measured.
- Coordinate-frame offsets must be recalibrated for other simulation environments or hardware.

The demonstrated mission should not be interpreted as proof of these unverified behaviours.

## 12. Safety Notes

This project is intended for simulation and research evaluation.

Do not deploy it on physical UAV hardware without additional safety validation, coordinate-frame calibration, failsafe testing, and controlled flight testing.


## 13. Package Structure

```text
uav_ugv-challenge-bashar/
├── README.md
├── docs/
│   ├── uav_design.md
│   └── bug_report.md
├── results/
├── submission_evidence/
│   └── mission_log_tracking_landing_20261201.csv
└── ros2_ws/
    └── src/
        └── uav_ugv_tracker/
            ├── launch/
            │   └── mission.launch.py
            ├── uav_ugv_tracker/
            │   ├── mission_controller.py
            │   ├── coordinate_frames.py
            │   ├── ugv_goal_detector.py
            │   └── px4_offboard_test.py
            └── test/
```

## 14. Troubleshooting

**Package not found**

Make sure the workspace has been built and sourced:

```bash
source /opt/ros/humble/setup.bash
source ~/uav-ugv-challenge-bashar/ros2_ws/install/setup.bash
```

**PX4 communication unavailable**

Check that PX4 SITL and the Micro XRCE-DDS Agent are running and that the required ROS 2 topics are available.

**Mission does not start**

Check PX4 position validity, vehicle status, Offboard heartbeat, and command acknowledgements.

**Tests fail**

Rebuild the package and inspect the detailed test output:

```bash
colcon test-result --verbose
```
## Demonstration Video

[Watch the UAV–UGV Mission Demonstration](<Screencast from Rabu 02 Dis 2026 01:41:40 AM +08.webm>)


## 15. Author

**Bashar Mustafa Ali Mohammed Ahmed**

Research Engineer Take-Home Challenge

GitHub: `fahvm200-glitch`
