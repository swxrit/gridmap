"""Small 2-D pose helpers. A pose is (x, y, theta)."""
import math
import numpy as np


def wrap(a):
    """Wrap an angle (or numpy array of angles) into [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi if isinstance(a, np.ndarray) \
        else (a + math.pi) % (2 * math.pi) - math.pi


def relative(p_from, p_to):
    """Motion from pose p_from to pose p_to, expressed in p_from's frame.
    Returns (dx, dy, dtheta)."""
    dx, dy = p_to[0] - p_from[0], p_to[1] - p_from[1]
    c, s = math.cos(p_from[2]), math.sin(p_from[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(p_to[2] - p_from[2]))


def compose(p, d):
    """Apply relative motion d=(dx,dy,dth) (in p's frame) to pose p."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return (p[0] + c * d[0] - s * d[1], p[1] + s * d[0] + c * d[1], wrap(p[2] + d[2]))


def sensor_pose(pose, servo_angle, offset_x):
    """World position + pointing direction of the sonar for a robot pose."""
    x, y, th = pose
    return (x + offset_x * math.cos(th), y + offset_x * math.sin(th), wrap(th + servo_angle))
