
# UAV System Design Report
## UAV–UGV Tracking and Landing Assistance

**Candidate:** Bashar Mustafa Ali Mohammed Ahmed  
**Project:** Research Engineer Take-Home Challenge  
**Platform:** ROS 2 Humble, PX4 Autopilot SITL and Gazebo

---

## 1. Introduction

This project implements a ROS 2-based UAV mission controller designed to support autonomous search, UGV tracking, goal assistance, and landing in a simulated environment.

The UAV uses PX4 Autopilot for flight control, while ROS 2 provides the mission-level decision-making and communication between software components.

The design focuses on modularity, mission-state management, position monitoring, safe startup sequencing, and controlled transition to the PX4 native landing mode.

## 2. System Architecture

The system consists of the following main components:

### 2.1 Mission Controller

The `mission_controller.py` node is responsible for:

- Monitoring PX4 vehicle status and local position.
- Managing the UAV mission state machine.
- Publishing Offboard control messages and position setpoints.
- Monitoring UGV position freshness.
- Calculating UAV–UGV separation.
- Managing search, tracking, hold, assistance, and landing transitions.
- Requesting PX4 landing and disarming after landing confirmation.

### 2.2 UGV Goal Detector

The `ugv_goal_detector.py` node monitors the UGV position against a configured goal location.

When the UGV is within the configured goal tolerance, the node generates a goal event for the mission controller.

### 2.3 Coordinate Conversion

The `coordinate_frames.py` module converts horizontal coordinates between Gazebo ENU-style coordinates and PX4 local NED coordinates.

This conversion is necessary because both systems use different axis conventions.

### 2.4 PX4 and ROS 2 Communication

The mission controller communicates with PX4 through the ROS 2 PX4 interface using `px4_msgs`.

The Micro XRCE-DDS Agent provides communication between PX4 and ROS 2.


## 3. Mission Design and State Machine

The mission controller uses a finite-state-machine approach to organize the UAV behaviour.

| State | Function |
|---|---|
| TAKEOFF | Initialize flight and climb to operating altitude |
| SEARCH | Search for valid UGV position information |
| TRACK | Follow the UGV while maintaining the configured separation |
| HOLD | Maintain a safe position when UGV information becomes stale |
| ASSIST | Approach the configured goal or landing-assistance point |
| LAND | Request and monitor PX4 native landing |
| DONE | Complete the mission after disarming |

The intended mission sequence is:

TAKEOFF → SEARCH → TRACK → ASSIST → LAND → DONE

The controller also supports a HOLD transition when UGV position information becomes stale. Tracking can resume when valid position information returns.

## 4. Flight Control and Safety

### 4.1 Offboard Startup

Before requesting Offboard mode and arming, the controller checks for valid PX4 position and vehicle status information.

It publishes the required setpoints and heartbeat messages during startup. This helps ensure that PX4 receives the required Offboard control stream before the flight sequence begins.

### 4.2 Tracking Control

The controller calculates the horizontal separation between the UAV and UGV using their position estimates.

The default tracking tolerance is 2.0 m, and the default operating altitude is 5.0 m.

### 4.3 Stale Position Handling

The configured UGV position timeout is 1.0 second.

When position information becomes stale, the mission logic can transition into HOLD instead of continuing to follow an outdated target.

Recovery behaviour should be validated through dedicated simulation tests before operational deployment.

### 4.4 Landing Sequence

After the landing-assistance stage, the controller requests PX4's native AUTO.LAND mode.

It monitors the vehicle navigation state and landing confirmation before issuing a disarm command. The mission reaches DONE after the disarm acknowledgement and status checks.

## 5. Software Configuration

The principal launch parameters are:

| Parameter | Default |
|---|---:|
| Hover altitude | 5.0 m |
| Tracking tolerance | 2.0 m |
| UGV pose timeout | 1.0 s |
| Assistance altitude | 1.5 m |
| Search radius | 2.0 m |
| Goal tolerance | 0.30 m |

These values can be adjusted through the launch configuration.

## 6. Simulation and Verification

The system was evaluated using Ubuntu 22.04, ROS 2 Humble, PX4 SITL, and Gazebo.

The demonstrated simulation run included:

- PX4 Offboard startup and arming.
- UAV takeoff.
- SEARCH-to-TRACK transition.
- Reduction of UAV–UGV separation toward the tracking tolerance.
- Goal detection.
- ASSIST-to-LAND transition.
- PX4 native landing-mode acceptance and confirmation.
- Landing confirmation and disarm acknowledgement.

The ROS 2 package test suite completed with:

**37 tests, 0 errors, 0 failures, 0 skipped.**

## 7. Limitations and Future Work

The current demonstration uses a stationary UGV at approximately Gazebo position (3.0, 0.0).

Further work should include:

1. Testing with a moving UGV.
2. Testing intentional UGV pose dropouts and recovery.
3. Measuring landing position accuracy relative to the UGV.
4. Evaluating robustness under sensor noise and communication delays.
5. Calibrating coordinate-frame origins for other simulation environments.
6. Conducting additional failsafe and safety tests.

The current simulation results do not establish that these additional behaviours have been validated.

## 8. Conclusion

The developed system demonstrates a modular ROS 2 and PX4-based UAV mission architecture with startup checks, mission-state management, UGV tracking logic, goal assistance, and a monitored landing sequence.

The simulation provides a foundation for further evaluation of autonomous UAV–UGV cooperation and more comprehensive validation under dynamic operating conditions.
