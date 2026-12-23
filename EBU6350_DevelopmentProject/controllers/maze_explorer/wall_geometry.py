"""Fit cardinal wall geometry from onboard range observations only."""
import numpy as np

FORWARD_OFFSET = .034
LEFT_OFFSET = -.0018


def fit_wall_heading(angles, ranges):
    """Estimate true-minus-integrated heading using one nearby flat wall.

    Angles are relative to the assumed cardinal wall normal. For each trial
    heading offset b, the perpendicular centre distance must be constant:
      d = (range + forward_offset) cos(angle+b) - left_offset sin(angle+b).
    Reject scans that do not support a single nearby plane or a unique fit.
    """
    angles, ranges = np.asarray(angles), np.asarray(ranges)
    if (len(angles) < 5 or angles.shape != ranges.shape
            or not np.isfinite(angles).all() or not np.isfinite(ranges).all()
            or np.ptp(angles) < .55 or np.any(ranges < .035) or np.any(ranges > .23)):
        return None
    offsets = np.linspace(-.20, .20, 801)
    yaw = angles[:, None] + offsets[None, :]
    distances = (ranges[:, None]+FORWARD_OFFSET)*np.cos(yaw)-LEFT_OFFSET*np.sin(yaw)
    residual = distances.std(axis=0)
    at = int(residual.argmin())
    if at < 2 or at > len(offsets)-3 or residual[at] > .0014:
        return None
    distance = float(distances[:, at].mean())
    if not .075 < distance < .19:
        return None
    return float(offsets[at]), float(residual[at]), distance


def accepted_range_innovation(innovation, mapped):
    """A routine observation must not move the pose into another cell mode."""
    return abs(innovation) < (.060 if mapped else .045)


def terminal_wall_coordinate(target_axis, current_axis, sign, front, far_edge):
    """Associate a close end wall only near the target centre, never over open map edges."""
    remaining = sign*(target_axis-current_axis)
    if far_edge == 0 or not .012 < front < .040 or not -.015 < remaining < .095:
        return None
    plane = target_axis + sign*(.125-.01)
    measured = plane-sign*(front+FORWARD_OFFSET)
    if abs(measured-current_axis) > .085:
        return None
    return measured, plane
