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

from uav_ugv_tracker.coordinate_frames import (
    gazebo_enu_to_px4_ned_xy,
    horizontal_distance,
)


def test_enu_to_ned_axis_conversion():
    north, east = gazebo_enu_to_px4_ned_xy(
        gazebo_x=3.0,
        gazebo_y=2.0,
        gazebo_origin_x=0.0,
        gazebo_origin_y=0.0,
        px4_origin_north=0.0,
        px4_origin_east=0.0,
    )

    assert north == 2.0
    assert east == 3.0


def test_conversion_with_different_origins():
    north, east = gazebo_enu_to_px4_ned_xy(
        gazebo_x=3.0,
        gazebo_y=2.0,
        gazebo_origin_x=1.0,
        gazebo_origin_y=1.0,
        px4_origin_north=10.0,
        px4_origin_east=20.0,
    )

    assert north == 11.0
    assert east == 22.0


def test_horizontal_distance():
    distance = horizontal_distance(
        north_a=0.0,
        east_a=0.0,
        north_b=3.0,
        east_b=4.0,
    )

    assert distance == 5.0


def test_zero_horizontal_distance():
    distance = horizontal_distance(
        north_a=2.0,
        east_a=3.0,
        north_b=2.0,
        east_b=3.0,
    )

    assert distance == 0.0
