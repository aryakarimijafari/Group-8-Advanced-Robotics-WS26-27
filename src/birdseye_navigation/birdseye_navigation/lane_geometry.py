"""Shared constants and frame conversions.

Robot frame: x forward, y left, metres, origin at the wheel axle.
Bird's-eye image: column u = (Y_MAX - y) * SCALE, row v = (X_MAX - x) * SCALE.
"""
import math

import numpy as np

from .configuration import BIRDSEYE, NAVIGATION, ROBOT, TRACK

X_MIN, X_MAX = BIRDSEYE['x_min_m'], BIRDSEYE['x_max_m']
Y_MIN, Y_MAX = BIRDSEYE['y_min_m'], BIRDSEYE['y_max_m']
SCALE = BIRDSEYE['pixels_per_metre']
LANE_WIDTH = TRACK['lane_width_m']
LANE_WIDTH_MIN = TRACK['lane_width_min_m']
LANE_WIDTH_MAX = TRACK['lane_width_max_m']
TAPE_WIDTH = TRACK['tape_width_m']
WHEEL_DIAMETER = ROBOT['wheel_diameter_m']
WHEEL_BASE = ROBOT['wheel_base_m']
STEP = NAVIGATION['path_step_m']


def toPixel(points):
    """Robot frame (metres) -> bird's-eye pixel (u, v)."""
    p = np.asarray(points, dtype=float)
    return np.stack(((Y_MAX - p[..., 1]) * SCALE,
                     (X_MAX - p[..., 0]) * SCALE), axis=-1).round().astype(np.int32)


def toGround(points):
    """Bird's-eye pixel (u, v) -> robot frame (metres)."""
    p = np.asarray(points, dtype=float)
    return np.stack((X_MAX - p[..., 1] / SCALE,
                     Y_MAX - p[..., 0] / SCALE), axis=-1)


def pathArc(path):
    """Cumulative arc length along a polyline."""
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]


def wrapAngle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def worldPoints(points, pose):
    """Robot frame at pose (x, y, yaw) -> world (odometry) frame."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + pose[:2]


def localPoints(points, pose):
    """World (odometry) frame -> robot frame at pose (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (np.asarray(points) - pose[:2]) @ np.array([[c, -s], [s, c]])
