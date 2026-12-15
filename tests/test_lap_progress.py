import numpy as np
import pytest

from baja_perception_sim.geometry import lap_distance


def test_full_lap_across_seam():
    indices = np.arange(75, 176) % 100
    assert lap_distance(indices, 100, 150) == pytest.approx(150)


def test_out_and_back_does_not_count_as_a_lap():
    indices = np.r_[np.arange(75), np.arange(74, -1, -1)]
    assert lap_distance(indices, 100, 150) < 150
    assert lap_distance([], 100, 150) == 0
