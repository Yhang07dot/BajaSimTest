import sys
from pathlib import Path
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/algorithms/baja_demo_slam'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/algorithms/baja_demo_perception'))
from baja_demo_slam.scan import laser_ranges, ground_level_returns


def test_projection_keeps_nearest_and_filters_ground_invalid_and_vehicle():
    points = [[5, 0, 0], [8, 0, 1], [0, 6, .2], [4, 0, -.457],
              [1, 0, 0], [float('nan'), 0, 0], [31, 0, 0]]
    scan = laser_ranges(points)
    assert scan[360] == pytest.approx(5)
    assert scan[540] == pytest.approx(6)
    assert np.isfinite(scan).sum() == 2


def test_rear_seam_and_unknown_space():
    scan = laser_ranges([[-5, 0, .1]])
    assert scan[0] == pytest.approx(5)
    assert np.isinf(laser_ranges([])).all()


def test_ground_leveling_recovers_obstacle_positions_under_pitch():
    rng = np.random.default_rng(60)
    ground = rng.uniform([-20, -20, -.457], [20, 20, -.457], (3000, 3))
    obstacles = np.array([[5., 0, .5], [0, 8, .2], [-5, -2, 1.]])
    a = .14
    rotation = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0],
                         [-np.sin(a), 0, np.cos(a)]])
    observed = np.r_[ground, obstacles] @ rotation.T
    leveled = ground_level_returns(observed)
    assert leveled is not None
    np.testing.assert_allclose(leveled, obstacles, atol=1e-10)


def test_ground_leveling_falls_back_without_ground_evidence():
    assert ground_level_returns([]) is None
    assert ground_level_returns([[5, 0, 1]]) is None
