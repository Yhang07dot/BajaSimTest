from types import SimpleNamespace

import numpy as np

from baja_demo_perception.detector import (GROUND_Z, boundary_chains,
                                           classify, cluster_2d, decode_cloud,
                                           detect_objects, estimate_ground,
                                           segment_distances)


def test_decode_cloud_respects_row_padding():
    fields = [SimpleNamespace(name=name, offset=4 * i)
              for i, name in enumerate(('x', 'y', 'z'))]
    data = bytearray(2 * 2 * 20)
    view = np.ndarray((2, 2, 3), dtype='<f4', buffer=data, strides=(40, 20, 4))
    view[:] = np.arange(12).reshape(2, 2, 3)
    cloud = SimpleNamespace(fields=fields, data=data, width=2, height=2,
                            row_step=40, point_step=20, is_bigendian=False)
    np.testing.assert_equal(decode_cloud(cloud), np.arange(12).reshape(4, 3))


def test_cluster_2d_separates_objects():
    points = np.array([[0., 0., 0.], [0.1, 0., 0.], [3., 0., 0.]])
    labels = cluster_2d(points, eps=0.55)
    assert labels[0] == labels[1]
    assert labels[0] != labels[2]


def test_segment_distances_uses_finite_segments():
    points = np.array([[0., 1.], [2., 0.], [5., 0.]])
    lines = [np.array([[0., 0.], [2., 0.]])]
    np.testing.assert_allclose(segment_distances(points, lines), [1., 0., 3.])


def test_estimate_ground_on_flat_road():
    rng = np.random.default_rng(3)
    points = np.column_stack([
        rng.uniform(1.0, 20.0, 400),
        rng.uniform(-5.0, 5.0, 400),
        GROUND_Z + rng.normal(0.0, 0.01, 400),
    ])
    assert abs(estimate_ground(points) - GROUND_Z) < 0.03


def _cone(cx, cy):
    return np.array([[cx, cy, GROUND_Z + 0.10],
                     [cx, cy, GROUND_Z + 0.20],
                     [cx, cy, GROUND_Z + 0.30]])


def _scene():
    boundary = np.vstack([_cone(x, 6.0) for x in np.arange(2.0, 10.0, 0.5)] +
                         [_cone(x, -6.0) for x in np.arange(2.0, 10.0, 0.5)])
    obstacle = np.array([[7.9, 1.9, GROUND_Z + 0.05], [8.2, 2.1, GROUND_Z + 0.10],
                         [7.8, 2.2, GROUND_Z + 0.45], [8.1, 1.8, GROUND_Z + 0.70]])
    return np.vstack([boundary, obstacle])


def test_boundary_chain_from_cone_line():
    points = _scene()
    chains = boundary_chains(points, GROUND_Z)
    assert len(chains) == 2
    assert all(len(chain) >= 3 for chain in chains)
    assert all(abs(np.mean(chain[:, 1])) > 5.0 for chain in chains)


def test_detect_objects_excludes_boundary_points():
    points = _scene()
    chains = boundary_chains(points, GROUND_Z)
    detections = detect_objects(points, GROUND_Z, chains)
    assert len(detections) == 1
    np.testing.assert_allclose(detections[0]['center'][:2], [8.0, 2.0], atol=0.25)
    assert detections[0]['size'][2] > 0.4
    assert detections[0]['class_id'] in {'box', 'barrel'}


def test_classify_size_priors():
    assert classify([0.5, 0.5], 1.7) == 'person'
    assert classify([0.3, 0.3], 0.35) == 'cone'
    assert classify([0.55, 0.55], 0.8) == 'barrel'
    assert classify([0.8, 0.6], 0.5) == 'box'


def test_empty_inputs():
    empty = np.empty((0, 3))
    assert boundary_chains(empty, GROUND_Z) == []
    assert detect_objects(empty, GROUND_Z, []) == []
