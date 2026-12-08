"""Semantic evidence, abstention and sensor projection without ROS or truth."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/algorithms/baja_demo_perception'))
from baja_demo_perception.fusion import BoundaryColour
from baja_demo_perception.geometry import classify_shape, inside_observed_corridor


def observation(colour, height=.8):
    # Foreground patch surrounded by a much larger differently coloured road.
    image = np.full((81, 101, 3), [20, 100, 30], dtype=np.uint8)
    image[25:56, 35:66] = colour
    camera = BoundaryColour(image, [100, 0, 50, 0, 100, 40, 0, 0, 1],
                            [0, 0, 0], [0, 0, 0, 1])
    points = np.array([[x, y, 10] for x in (-.6, 0, .6) for y in (-.6, 0, .6)])
    return camera, {'_points': points, '_height': height}


@pytest.mark.parametrize('label,colour,height', [
    ('box', [94, 68, 33], .8), ('barrel', [43, 111, 88], .8),
    ('cone', [189, 126, 29], .4), ('person', [44, 74, 108], 1.65)])
@pytest.mark.parametrize('shade', [.55, 1.0])
def test_recognizes_four_materials_using_only_projected_returns(label, colour, height, shade):
    camera, box = observation(np.asarray(colour)*shade, height)
    predicted, score = camera.classify(box)
    assert predicted == label
    assert .5 < score <= .95


@pytest.mark.parametrize('colour,height', [([100, 100, 100], .8),
    ([0, 0, 0], .8), ([220, 99, 7], 2.8), ([38, 89, 204], .3),
    ([255, 0, 0], 2.8)])
def test_unknown_material_or_incompatible_shape_is_not_forced_into_a_class(colour, height):
    camera, box = observation(colour, height)
    assert camera.classify(box)[0] == 'unknown_obstacle'


def test_abstains_with_sparse_behind_camera_or_offscreen_returns():
    camera, box = observation([94, 68, 33])
    for points in ([], [[0, 0, 10]], [[0, 0, -10]]*5, [[100, 0, 10]]*5):
        box['_points'] = np.asarray(points).reshape(-1, 3)
        assert camera.classify(box)[0] == 'unknown_obstacle'


def test_mixed_surface_colours_abstain_instead_of_background_majority_vote():
    camera, box = observation([94, 68, 33])
    camera.rgb[:, :50] = [25, 165, 100]
    assert camera.classify(box)[0] == 'unknown_obstacle'


def test_person_clothing_can_identify_neutral_head_and_legs_without_majority_pixels():
    camera, box = observation([70, 70, 70], 1.65)
    # Three out of nine range samples hit the shirt; the rest are neutral.
    camera.rgb[25:37, 35:66] = [44, 74, 108]
    assert camera.classify(box)[0] == 'person'


def test_sparse_cone_requires_a_visible_orange_region_not_just_one_noisy_pixel():
    camera, box = observation([189, 126, 29], .3)
    box['_points'] = np.array([[0, 0, 10.]])
    assert camera.classify(box)[0] == 'cone'
    camera, box = observation([70, 70, 70], .3)
    box['_points'] = np.array([[0, 0, 10.]])
    camera.rgb[40, 50] = [189, 126, 29]
    assert camera.classify(box)[0] == 'unknown_obstacle'


def test_partially_visible_object_keeps_consistent_camera_evidence():
    camera, box = observation([94, 68, 33], .8)
    box['_points'] = np.r_[box['_points'][:3], [[100, 0, 10.]]*6]
    assert camera.classify(box)[0] == 'box'


def test_shape_fallback_distinguishes_vertical_person_cylinder_and_flat_face():
    rng = np.random.default_rng(89)
    z = rng.uniform(.15, .8, 100)
    theta = rng.uniform(-1.1, 1.1, 100)
    barrel = np.c_[10+.275*np.cos(theta), 3+.275*np.sin(theta), z]
    barrel += rng.normal(0, .003, barrel.shape)
    face = np.c_[np.full(100,10.), rng.uniform(2.7,3.3,100), z]
    face += rng.normal(0, .003, face.shape)
    person = rng.uniform([9.75,2.75,.1],[10.25,3.25,1.65],(100,3))
    for points, height, expected in [(barrel,.85,'barrel'),(face,.85,'box'),(person,1.65,'person')]:
        assert classify_shape({'_points':points, '_height':height})[0] == expected
    assert classify_shape({'_points':person, '_height':2.9})[0] == 'unknown_obstacle'
    assert classify_shape({'_points':barrel[:2], '_height':.85})[0] == 'unknown_obstacle'


def test_cone_corridor_requires_two_observed_sides_and_margin_without_extrapolation():
    sides = [{'side':1,'points':np.array([[3.,6,0],[15,6,0]])},
             {'side':2,'points':np.array([[3.,-6,0],[15,-6,0]])}]
    assert inside_observed_corridor(np.array([10.,3,0]), sides)
    for point in ([10,5.8,0],[10,7,0],[2,0,0],[16,0,0]):
        assert not inside_observed_corridor(np.array(point,float), sides)
    assert not inside_observed_corridor(np.array([10.,0,0]), sides[:1])
