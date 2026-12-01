# Copyright 2026 Bashar Mustafa Ali Mohammed Ahmed
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Isolated tests for PX4 startup safety interlocks."""

from unittest.mock import Mock

import pytest

from px4_msgs.msg import VehicleStatus
from uav_ugv_tracker.mission_controller import MissionController


def make_controller(phase, now):
    """Create an isolated controller object without initializing a ROS node."""
    controller = MissionController.__new__(MissionController)

    controller.startup_phase = phase
    controller.pose_timeout = 1.0
    controller.last_vehicle_status_time = now
    controller.vehicle_arming_state = (
        VehicleStatus.ARMING_STATE_DISARMED
    )
    controller.vehicle_preflight_checks_pass = False

    controller.startup_hold_position = (0.0, 0.0, 0.0)
    controller.startup_prestream_start_time = now - 2.0
    controller.startup_phase_start_time = now

    controller.vehicle_landed = True
    controller.last_vehicle_landed_time = now

    controller.vehicle_nav_state = (
        VehicleStatus.NAVIGATION_STATE_OFFBOARD
    )
    controller.vehicle_system_id = 1
    controller.vehicle_component_id = 1

    controller.startup_mode_ack_result = None
    controller.startup_arm_ack_result = None

    controller.get_logger = Mock()
    controller.publish_position_setpoint = Mock()
    controller.send_startup_offboard_command = Mock()
    controller.send_startup_arm_command = Mock()
    controller.publish_startup_fallback_hold = Mock()

    return controller


@pytest.mark.parametrize('preflight_status', [None, False])
def test_waiting_for_estimator_blocks_without_preflight(
    preflight_status,
):
    """Do not leave estimator wait until PX4 pre-flight checks pass."""
    now = 100.0
    controller = make_controller('WAITING_FOR_ESTIMATOR', now)
    controller.vehicle_preflight_checks_pass = preflight_status

    ready = controller.update_startup_sequence(now)

    assert ready is False
    assert controller.startup_phase == 'WAITING_FOR_ESTIMATOR'
    controller.send_startup_offboard_command.assert_not_called()
    controller.send_startup_arm_command.assert_not_called()


def test_prestream_blocks_offboard_request_without_preflight():
    """Do not request Offboard mode when pre-flight checks are false."""
    now = 100.0
    controller = make_controller('PRESTREAM', now)

    ready = controller.update_startup_sequence(now)

    assert ready is False
    assert controller.startup_phase == 'PRESTREAM'
    controller.publish_position_setpoint.assert_called_once()
    controller.send_startup_offboard_command.assert_not_called()
    controller.send_startup_arm_command.assert_not_called()


def test_offboard_state_blocks_arm_request_without_preflight():
    """Do not request arming when PX4 pre-flight checks are false."""
    now = 100.0
    controller = make_controller('WAITING_FOR_OFFBOARD', now)

    ready = controller.update_startup_sequence(now)

    assert ready is False
    assert controller.startup_phase == 'WAITING_FOR_OFFBOARD'
    controller.publish_position_setpoint.assert_called_once()
    controller.send_startup_arm_command.assert_not_called()
