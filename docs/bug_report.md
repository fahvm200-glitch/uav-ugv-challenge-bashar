
# Bug Report: UAV–UGV Coordinate Frame Conversion

## 1. Summary

During simulation testing, the UAV initially calculated an incorrect horizontal target position for the UGV. This caused the UAV–UGV separation calculation and tracking target to be incorrect.

## 2. Root Cause

Gazebo and PX4 use different horizontal coordinate conventions:

- Gazebo: X corresponds to East and Y corresponds to North.
- PX4 local NED: North and East are represented on separate axes.

The coordinate conversion function correctly mapped the Gazebo axes. However, the controller incorrectly passed the UAV's current PX4 position as the UGV's origin offsets.

This effectively added the UAV's current position to the UGV target position a second time.

## 3. Correction

The controller was modified to use zero horizontal origin offsets for the tested simulation:

```python
return gazebo_enu_to_px4_ned_xy(
    self.ugv_position[0],
    self.ugv_position[1],
    self.gazebo_origin_x,
    self.gazebo_origin_y,
    0.0,
    0.0,
)
```

The conversion now maps the UGV's Gazebo Y coordinate to PX4 North and Gazebo X coordinate to PX4 East, using the tested simulation origin.

## 4. Verification

After the correction:

- The package rebuilt successfully.
- The UAV approached the expected UGV target.
- The measured separation decreased from approximately 13.09 m to 2.65 m.
- The mission subsequently transitioned from TRACK to ASSIST and then LAND.
- PX4 accepted and confirmed the native AUTO.LAND request.
- Landing confirmation and disarm acknowledgement were observed.
- The mission transitioned to DONE.

The package test suite also passed:

**37 tests, 0 errors, 0 failures, 0 skipped.**

## 5. Scope and Limitations

The zero-offset configuration was verified in the current simulation only. Other environments may have different coordinate origins and require calibration.

The mission run does not independently verify dynamic UGV movement, stale-pose recovery, or quantitative landing accuracy.

## 6. Conclusion

The issue was caused by incorrect origin-offset handling in the controller, not by the axis conversion function itself. Correcting the offsets restored the expected target calculation in the tested simulation.
