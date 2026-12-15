"""Calibrated colour evidence must not silently use stale or invalid images."""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/algorithms/baja_demo_perception'))
from baja_demo_perception.fusion import BoundaryColour, aligned_image, image_rgb
from baja_demo_perception.geometry import perceive


@pytest.mark.parametrize('rgb,side', [([10, 20, 200], 1), ([200, 10, 10], 2),
                                    ([200, 100, 10], 0), ([80, 80, 80], 0)])
def test_projected_colour_and_orange_rejection(rgb, side):
    image = np.tile(rgb, (11, 11, 1)).astype(np.uint8)
    hint = BoundaryColour(image, [10, 0, 5, 0, 10, 5, 0, 0, 1], [0, 0, 0], [0, 0, 0, 1])
    assert hint([0, 0, 10]) == side
    assert hint([0, 0, -1]) == 0
    assert hint([100, 0, 10]) == 0


def test_image_strides_bgr_and_timestamp_tolerance():
    msg = SimpleNamespace(encoding='bgr8', height=1, width=1, step=4,
                          data=bytes([200, 20, 10, 255]))
    np.testing.assert_equal(image_rgb(msg), [[[10, 20, 200]]])
    assert aligned_image([], 1) is None
    images = [(1., None, 'optical'), (2., None, 'optical')]
    assert aligned_image(images, 1.05)[0] == 1
    assert aligned_image(images, 1.5) is None
    msg.encoding = 'mono8'
    with pytest.raises(ValueError):
        image_rgb(msg)


def test_colour_supports_short_boundary_and_does_not_hide_large_object():
    rng = np.random.default_rng(50)
    ground = rng.uniform([3, -10, -.46], [25, 10, -.45], (4000, 3))
    cones = np.array([[8., -6, -.25], [8.5, -6, -.25]])
    box = rng.uniform([10, 2, -.2], [10.8, 2.8, .7], (300, 3))
    xyz = np.r_[ground, cones, box]
    _, lidar_lines = perceive(xyz)
    assert lidar_lines == []
    # Even if a large object's projected pixel is blue, its geometry must
    # prevent it from being silently discarded as a boundary cone.
    boxes, lines = perceive(xyz, boundary_hint=lambda centre: 2)
    assert len(boxes) == 1
    assert len(lines) == 1 and lines[0]['side'] == 2
