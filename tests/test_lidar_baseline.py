from types import SimpleNamespace

import numpy as np

from baja_lidar_baseline.detector import obstacle_boxes, xyz_view


def test_padded_cloud_skips_ring_and_padding():
    fields = [SimpleNamespace(name=name, offset=4*i, datatype=7, count=1)
              for i, name in enumerate("xyz")]
    data = bytearray(88)
    points = np.ndarray((2, 2, 3), dtype="<f4", buffer=data, strides=(44, 20, 4))
    points[:] = np.arange(12).reshape(2, 2, 3)
    cloud = SimpleNamespace(fields=fields, data=data, width=2, height=2,
                            row_step=44, point_step=20, is_bigendian=False)
    np.testing.assert_equal(xyz_view(cloud), np.arange(12).reshape(4, 3))


def test_two_obstacles_above_flat_ground():
    cluster = np.array([[6., 1., 0.], [6.1, 1., .2], [6., 1.2, .4], [6.1, 1.2, .6]])
    ground = cluster.copy()
    ground[:, 2] = -.457
    boxes = obstacle_boxes(np.vstack([ground, cluster, cluster + [3., 0., 0.],
                                      [np.nan, 0., 1.]]))
    assert len(boxes) == 2
    np.testing.assert_allclose(boxes[0][0], [6.05, 1.1, .3])
    np.testing.assert_allclose(boxes[1][0], [9.05, 1.1, .3])
    assert all(np.all(size > 0) and 0 < score <= 1 for _, size, score in boxes)


def test_empty_and_ground_only_frames():
    assert obstacle_boxes(np.empty((0, 3))) == []
    assert obstacle_boxes(np.array([[8., 0., -.457]] * 10)) == []
