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


import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional


def is_newer_timestamp(
    timestamp_ns: int,
    previous_timestamp_ns: Optional[int],
) -> bool:
    """Return whether a source timestamp is positive and strictly newer."""
    return (
        timestamp_ns > 0
        and (
            previous_timestamp_ns is None
            or timestamp_ns > previous_timestamp_ns
        )
    )


class MissionState(Enum):
    """States of the UAV-UGV mission."""

    TAKEOFF = auto()
    SEARCH = auto()
    TRACK = auto()
    HOLD = auto()
    ASSIST = auto()
    LAND = auto()
    DONE = auto()


@dataclass(frozen=True)
class MissionConfig:
    """Configuration parameters for mission decisions."""

    pose_timeout_s: float = 1.0
    hold_duration_s: float = 1.0

    def __post_init__(self):
        if not math.isfinite(self.pose_timeout_s) or self.pose_timeout_s <= 0:
            raise ValueError(
                "pose_timeout_s must be a finite number greater than zero"
            )

        if (
            not math.isfinite(self.hold_duration_s)
            or self.hold_duration_s < 0.0
        ):
            raise ValueError(
                "hold_duration_s must be finite and non-negative"
            )


class MissionStateMachine:
    """Decide the next mission state from the current mission conditions."""

    def __init__(self, config: Optional[MissionConfig] = None):
        self.config = config or MissionConfig()
        self.state = MissionState.TAKEOFF

    def update(
        self,
        *,
        takeoff_complete: bool = False,
        pose_age_s: Optional[float] = None,
        goal_reached: bool = False,
        assist_complete: bool = False,
        landed_and_disarmed: bool = False,
        hold_elapsed_s: float = 0.0,
    ) -> MissionState:
        """Update the mission state using the latest available conditions."""
        pose_is_fresh = (
            pose_age_s is not None
            and math.isfinite(pose_age_s)
            and 0.0 <= pose_age_s <= self.config.pose_timeout_s
        )

        if self.state == MissionState.TAKEOFF:
            if takeoff_complete:
                self.state = MissionState.SEARCH

        elif self.state == MissionState.SEARCH:
            if pose_is_fresh:
                if goal_reached:
                    self.state = MissionState.ASSIST
                else:
                    self.state = MissionState.TRACK

        elif self.state == MissionState.TRACK:
            if not pose_is_fresh:
                self.state = MissionState.HOLD
            elif goal_reached:
                self.state = MissionState.ASSIST

        elif self.state == MissionState.HOLD:
            if pose_is_fresh:
                if goal_reached:
                    self.state = MissionState.ASSIST
                else:
                    self.state = MissionState.TRACK
            elif (
                math.isfinite(hold_elapsed_s)
                and hold_elapsed_s >= self.config.hold_duration_s
            ):
                self.state = MissionState.SEARCH

        elif self.state == MissionState.ASSIST:
            if assist_complete:
                self.state = MissionState.LAND

        elif self.state == MissionState.LAND:
            if landed_and_disarmed:
                self.state = MissionState.DONE

        return self.state
