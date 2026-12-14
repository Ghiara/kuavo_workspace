"""ROS-free selection and joint ownership for a WebXR teleoperation session."""

import numpy as np


def selected_sides(side="both"):
    if side not in ("left", "right", "both"):
        raise ValueError("teleop_side must be left, right or both; got {!r}".format(side))
    return ("left", "right") if side == "both" else (side,)


def inactive_joint_slice(side):
    selected_sides(side)
    return {"left": slice(7, 14), "right": slice(0, 7), "both": slice(0, 0)}[side]


def merge_teleop_joints(target, reference, side):
    """Validate the transport, then assign unselected joints to the session hold."""
    selected_sides(side)
    result = np.asarray(target, dtype=float).reshape(14).copy()
    if not np.all(np.isfinite(result)):
        raise ValueError("IK joints must be finite")
    if side != "both":
        if reference is None:
            raise ValueError("single-arm teleoperation hold reference is not ready")
        hold = np.asarray(reference, dtype=float).reshape(14)
        if not np.all(np.isfinite(hold)):
            raise ValueError("hold joints must be finite")
        inactive = inactive_joint_slice(side)
        result[inactive] = hold[inactive]
    return result
