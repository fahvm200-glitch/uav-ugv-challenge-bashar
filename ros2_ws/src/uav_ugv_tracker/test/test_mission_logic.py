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


import pytest

from uav_ugv_tracker.mission_logic import (
    MissionConfig,
    MissionState,
    MissionStateMachine,
    is_newer_timestamp,
)


def test_initial_state_is_takeoff():
    machine = MissionStateMachine()
    assert machine.state == MissionState.TAKEOFF


def test_takeoff_transitions_to_search():
    machine = MissionStateMachine()

    state = machine.update(takeoff_complete=True)

    assert state == MissionState.SEARCH


def test_search_waits_for_fresh_pose():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)

    state = machine.update(pose_age_s=None)

    assert state == MissionState.SEARCH


def test_search_transitions_to_track():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)

    state = machine.update(pose_age_s=0.5)

    assert state == MissionState.TRACK


def test_track_transitions_to_hold_when_pose_is_stale():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)
    machine.update(pose_age_s=0.2)

    state = machine.update(pose_age_s=1.1)

    assert state == MissionState.HOLD


def test_hold_resumes_track_when_pose_returns():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)
    machine.update(pose_age_s=0.2)
    machine.update(pose_age_s=1.1)

    state = machine.update(pose_age_s=0.3)

    assert state == MissionState.TRACK


def test_track_transitions_to_assist_at_goal():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)
    machine.update(pose_age_s=0.2)

    state = machine.update(
        pose_age_s=0.2,
        goal_reached=True,
    )

    assert state == MissionState.ASSIST


def test_assist_transitions_to_land():
    machine = MissionStateMachine()
    machine.state = MissionState.ASSIST

    state = machine.update(assist_complete=True)

    assert state == MissionState.LAND


def test_land_transitions_to_done():
    machine = MissionStateMachine()
    machine.state = MissionState.LAND

    state = machine.update(landed_and_disarmed=True)

    assert state == MissionState.DONE


def test_pose_exactly_at_timeout_is_fresh():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)

    state = machine.update(pose_age_s=1.0)

    assert state == MissionState.TRACK


def test_negative_pose_age_is_not_fresh():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)

    state = machine.update(pose_age_s=-0.1)

    assert state == MissionState.SEARCH


def test_invalid_pose_timeout_is_rejected():
    with pytest.raises(ValueError):
        MissionConfig(pose_timeout_s=0.0)


@pytest.mark.parametrize(
    "invalid_timeout",
    [float("nan"), float("inf"), float("-inf")],
)
def test_non_finite_pose_timeout_is_rejected(invalid_timeout):
    with pytest.raises(ValueError):
        MissionConfig(pose_timeout_s=invalid_timeout)


@pytest.mark.parametrize(
    "invalid_pose_age",
    [float("nan"), float("inf"), float("-inf")],
)
def test_non_finite_pose_age_is_not_fresh(invalid_pose_age):
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)

    state = machine.update(pose_age_s=invalid_pose_age)

    assert state == MissionState.SEARCH


def test_hold_transitions_to_search_when_pose_remains_stale():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)
    machine.update(pose_age_s=0.2)

    state = machine.update(pose_age_s=1.1)
    assert state == MissionState.HOLD

    state = machine.update(
        pose_age_s=1.2,
        hold_elapsed_s=1.0,
    )
    assert state == MissionState.SEARCH


def test_hold_persists_until_hold_duration_has_elapsed():
    machine = MissionStateMachine()
    machine.update(takeoff_complete=True)
    machine.update(pose_age_s=0.2)

    state = machine.update(pose_age_s=1.1)
    assert state == MissionState.HOLD

    state = machine.update(
        pose_age_s=1.2,
        hold_elapsed_s=0.9,
    )
    assert state == MissionState.HOLD

    state = machine.update(
        pose_age_s=1.3,
        hold_elapsed_s=1.0,
    )
    assert state == MissionState.SEARCH


def test_first_positive_source_timestamp_is_accepted():
    assert is_newer_timestamp(1, None)


def test_zero_source_timestamp_is_rejected():
    assert not is_newer_timestamp(0, None)


def test_negative_source_timestamp_is_rejected():
    assert not is_newer_timestamp(-1, None)


def test_duplicate_source_timestamp_is_rejected():
    assert not is_newer_timestamp(100, 100)


def test_backward_source_timestamp_is_rejected():
    assert not is_newer_timestamp(99, 100)


def test_forward_source_timestamp_is_accepted():
    assert is_newer_timestamp(101, 100)
