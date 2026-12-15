"""Evaluation only: align the initial gauge, without fitting later motion."""
import numpy as np


def initial_alignment(estimate, truth, reference=None):
    """Use a fixed map-to-truth gauge when reference=(map_pose, truth_pose).

    A saved-map localization evaluation must retain its training-run gauge;
    aligning to the new first pose would hide localization startup error.
    """
    estimate, truth = np.asarray(estimate, float), np.asarray(truth, float)
    map_pose, truth_pose = (estimate[0], truth[0]) if reference is None else np.asarray(reference, float)
    angle = truth_pose[2]-map_pose[2]
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -s], [s, c]])
    xy = estimate[:, :2] @ rotation.T
    xy += truth_pose[:2]-map_pose[:2] @ rotation.T
    yaw = estimate[:, 2]+angle
    yaw_error = np.arctan2(np.sin(yaw-truth[:, 2]), np.cos(yaw-truth[:, 2]))
    return np.c_[xy, yaw], np.linalg.norm(xy-truth[:, :2], axis=1), yaw_error
