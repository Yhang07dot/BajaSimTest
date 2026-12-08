"""Offline regression of observed geometry; does not require ROS imports."""
import sys
import struct
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/algorithms/baja_demo_perception'))
from baja_demo_perception.geometry import decode_xyz, transform_xyz, perceive, order_chain


@pytest.mark.parametrize('big', [False, True])
def test_cloud_padding_endianness_invalid(big):
    data = bytearray(64)
    for offset, xyz in ((0, (1, 2, 3)), (32, (4, 5, 6))):
        struct.pack_into(('>' if big else '<')+'fff', data, offset, *xyz)
    cloud = SimpleNamespace(fields=[SimpleNamespace(name=k, offset=i*4, datatype=7, count=1)
                                    for i, k in enumerate(('x', 'y', 'z'))],
                            width=1, height=2, point_step=20, row_step=32,
                            is_bigendian=big, data=data)
    np.testing.assert_equal(decode_xyz(cloud), [[1, 2, 3], [4, 5, 6]])
    struct.pack_into(('>' if big else '<')+'f', data, 0, float('nan'))
    np.testing.assert_equal(decode_xyz(cloud), [[4, 5, 6]])


def test_transform_uses_rotation_and_translation():
    result = transform_xyz(np.array([[1., 0, 0]]), [0, 0, 1.043],
                           [0, 0, np.sqrt(.5), np.sqrt(.5)])
    np.testing.assert_allclose(result, [[0, 1, 1.043]], atol=1e-12)


def scene():
    rng = np.random.default_rng(12)
    ground = rng.uniform([3, -10, -.46], [25, 10, -.45], (4000, 3))
    box = rng.uniform([10, 2, -.25], [10.8, 2.8, .7], (300, 3))
    cones = [rng.uniform([x-.05, y-.05, -.30], [x+.05, y+.05, -.17], (15, 3))
             for y in (-6, 6) for x in np.arange(8, 13, .5)]
    return np.concatenate([ground, box] + cones)


def test_obstacle_and_two_observed_boundaries_without_cone_false_positives():
    boxes, boundaries = perceive(scene())
    assert len(boxes) == 1
    np.testing.assert_allclose(boxes[0]['centre'][:2], [10.4, 2.4], atol=.15)
    assert {b['side'] for b in boundaries} == {1, 2}
    for line in boundaries:
        assert len(line['points']) >= 5
        assert np.all(np.linalg.norm(np.diff(line['points'][:, :2], axis=0), axis=1) <= 1.2)


def test_empty_or_unsupported_ground_does_not_invent_results():
    assert perceive(np.empty((0, 3))) == ([], [])
    assert perceive([[5, 2, 0], [float('inf'), 0, 0]]) == ([], [])


def test_isolated_small_obstacle_is_not_a_boundary():
    xyz = scene()
    xyz = xyz[np.abs(xyz[:, 1]) < 5]
    rng = np.random.default_rng(2)
    xyz = np.r_[xyz, rng.uniform([15, 3, -.30], [15.1, 3.1, -.17], (20, 3))]
    boxes, boundaries = perceive(xyz)
    assert len(boxes) == 2
    assert boundaries == []


def test_sparse_cone_returns_still_form_boundary_and_vertical_rings_merge():
    rng = np.random.default_rng(30)
    ground = rng.uniform([3, -10, -.46], [25, 10, -.45], (4000, 3))
    # One return per cone is common on a 16-beam lidar. Chain support is
    # required, so a single noisy return cannot create a boundary.
    cones = np.array([[x, 6, -.36] for x in np.arange(8, 13, .5)])
    rings = np.array([[10+dx, 3+dy, z] for z in (.1, .6, 1.1)
                      for dx, dy in ((0, 0), (.08, 0), (0, .08))])
    boxes, boundaries = perceive(np.r_[ground, cones, rings])
    assert len(boxes) == 1
    assert boxes[0]['size'][2] > .9
    assert len(boundaries) == 1
    assert boundaries[0]['side'] == 1


def test_sideways_curved_chain_uses_neighbours_instead_of_x_sort():
    t = np.linspace(-1.2, 1.2, 20)
    points = np.c_[8+2*np.cos(t), 6+2*np.sin(t), np.zeros(len(t))]
    points = points[np.random.default_rng(8).permutation(len(points))]
    path = points[order_chain(points)]
    assert len(path) == len(points)
    assert np.max(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)) < .3


def test_chain_does_not_bridge_disconnected_or_duplicate_points():
    points = np.array([[0., 0, 0], [0, 0, 0], [.5, 0, 0], [20, 0, 0]])
    path = order_chain(points)
    assert len(path) == 2
    assert 3 not in path


def test_camera_confirmed_sparse_target_is_not_absorbed_into_boundary_chain():
    rng = np.random.default_rng(63)
    ground = rng.uniform([3, -10, -.46], [25, 10, -.45], (4000, 3))
    blue = np.array([[x, 6, -.25] for x in np.arange(8, 13, .5)])
    orange = np.array([[10.25, 6.15, -.2]])
    class Evidence:
        def __call__(self, centre):
            return 1
        def classify(self, box):
            return ('cone', .9) if box['_height'] > .24 else ('unknown_obstacle', .5)
    boxes, lines = perceive(np.r_[ground, blue, orange], Evidence())
    assert len(boxes) == 1
    assert boxes[0]['_classification'][0] == 'cone'
    assert len(lines) == 1 and lines[0]['side'] == 1


def test_long_low_terrain_strip_does_not_become_an_obstacle():
    rng = np.random.default_rng(64)
    ground = rng.uniform([3, -10, -.46], [25, 10, -.45], (4000, 3))
    strip = np.array([[x, y, -.25] for x in np.arange(8, 11, .1) for y in (2., 2.08)])
    boxes, _ = perceive(np.r_[ground, strip])
    assert boxes == []


@pytest.mark.parametrize('sign,side', [(1, 2), (-1, 1)])
def test_boundary_retains_side_after_bending_across_vehicle_axis(sign, side):
    rng = np.random.default_rng(40)
    ground = rng.uniform([3, -10, -.46], [25, 10, -.45], (4000, 3))
    x = np.arange(5., 18., .4)
    y = sign * (-6 + .06*(x-5)**2)
    cones = np.c_[x, y, np.full(len(x), -.25)]
    boxes, boundaries = perceive(np.r_[ground, cones])
    assert boxes == []
    assert len(boundaries) == 1
    assert boundaries[0]['side'] == side
    assert np.max(sign * boundaries[0]['points'][:, 1]) > 1
