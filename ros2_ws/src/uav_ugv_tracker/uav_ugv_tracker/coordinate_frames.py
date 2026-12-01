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

"""Coordinate transformations between Gazebo ENU and PX4 NED frames."""


def gazebo_enu_to_px4_ned_xy(
    gazebo_x,
    gazebo_y,
    gazebo_origin_x,
    gazebo_origin_y,
    px4_origin_north,
    px4_origin_east,
):
    """
    Convert Gazebo world XY coordinates into PX4 local NED coordinates.

    The origins must describe the same physical starting position.
    Gazebo uses ENU, while PX4 uses NED.
    """
    north = px4_origin_north + (gazebo_y - gazebo_origin_y)
    east = px4_origin_east + (gazebo_x - gazebo_origin_x)

    return north, east


def horizontal_distance(north_a, east_a, north_b, east_b):
    """Calculate horizontal Euclidean distance between two NED positions."""
    delta_north = north_a - north_b
    delta_east = east_a - east_b

    return (delta_north ** 2 + delta_east ** 2) ** 0.5
