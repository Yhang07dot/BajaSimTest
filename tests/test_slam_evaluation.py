import sys
from pathlib import Path
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/algorithms/baja_demo_slam'))
from baja_demo_slam.evaluation import initial_alignment


def test_initial_gauge_rotation_translation_and_yaw_wrap():
    estimate = [[10, 20, np.pi/2], [10, 21, np.pi/2]]
    truth = [[0, 0, 0], [1, 0, 2*np.pi]]
    aligned, error, yaw_error = initial_alignment(estimate, truth)
    np.testing.assert_allclose(aligned[:, :2], [[0, 0], [1, 0]], atol=1e-12)
    np.testing.assert_allclose(error, 0, atol=1e-12)
    np.testing.assert_allclose(yaw_error, 0, atol=1e-12)


def test_later_drift_is_not_fitted_away():
    _, error, _ = initial_alignment([[0, 0, 0], [2, 0, 0]], [[0, 0, 0], [1, 0, 0]])
    assert error[-1] == pytest.approx(1)


def test_saved_map_gauge_does_not_remove_relocalization_error():
    # Training map origin (10,20,pi/2) corresponds to truth (0,0,0).
    aligned, error, heading = initial_alignment([[10, 22, np.pi/2+.1]], [[1, 0, 0]],
        reference=([10, 20, np.pi/2], [0, 0, 0]))
    np.testing.assert_allclose(aligned[0, :2], [2, 0], atol=1e-12)
    assert error[0] == pytest.approx(1)
    assert heading[0] == pytest.approx(.1)
