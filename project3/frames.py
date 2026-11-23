"""Proper ENU/NED rotation matching Team 4's core/frames.py convention.

Swapping horizontal components as well as changing the vertical sign preserves
right-handedness. This is a vector transformation, not a quaternion converter.
"""

from .contracts import Vector3, vector3


def ned_to_enu(value: object) -> Vector3:
    north, east, down = vector3(value)
    return east, north, -down


def enu_to_ned(value: object) -> Vector3:
    east, north, up = vector3(value)
    return north, east, -up
