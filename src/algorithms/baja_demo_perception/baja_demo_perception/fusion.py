"""Optional colour evidence from calibrated, time-aligned sensor observations."""
import numpy as np

from .geometry import transform_xyz, classify_shape
from .fixtures import classify_fixture


def image_rgb(msg):
    if msg.encoding not in ('rgb8', 'bgr8') or msg.step < msg.width*3:
        raise ValueError('Expected rgb8/bgr8 image with valid row stride')
    data = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    rgb = data[:, :msg.width*3].reshape(msg.height, msg.width, 3)
    return rgb if msg.encoding == 'rgb8' else rgb[:, :, ::-1]


def aligned_image(images, stamp, tolerance=.10):
    if not images:
        return None
    closest = min(images, key=lambda item: abs(item[0]-stamp))
    return closest if abs(closest[0]-stamp) <= tolerance else None


class BoundaryColour:
    """Project a compact low cluster to RGB; unknown evidence returns zero.

    This exploits the documented blue-left/red-right track convention. It
    is not a general semantic classifier and does not inspect scene labels.
    """
    def __init__(self, rgb, k, translation, quaternion):
        self.rgb = rgb
        self.k = np.asarray(k, float).reshape(3, 3)
        self.translation, self.quaternion = translation, quaternion

    def __call__(self, centre):
        p = transform_xyz(np.asarray([centre]), self.translation, self.quaternion)[0]
        if not np.isfinite(p).all() or p[2] <= .1:
            return 0
        pixel = self.k @ p
        u, v = np.rint(pixel[:2]/pixel[2]).astype(int)
        h, w = self.rgb.shape[:2]
        if not (1 <= u < w-1 and 1 <= v < h-1):
            return 0
        patch = self.rgb[v-1:v+2, u-1:u+2].astype(float)
        r, g, b = patch[..., 0], patch[..., 1], patch[..., 2]
        # Orange cones must remain obstacles. Red needs very little green;
        # dominance alone would also accept orange or brown objects.
        blue = (b > 40) & (b > 2*r) & (b > 2*g)
        red = (r > 40) & (r > 3*g) & (r > 3*b)
        if blue.mean() >= .67:
            return 1
        if red.mean() >= .67:
            return 2
        return 0

    def classify(self, box):
        if box['_height'] >= 1.9:
            fixture = classify_fixture(box,self.rgb,self.k,self.translation,self.quaternion)
            if fixture[0] != 'unknown_obstacle':
                return fixture
        label = self.classify_colour(box)
        return label if label[0] != 'unknown_obstacle' else classify_shape(box)

    def classify_colour(self, box):
        """Four-class simulation baseline from observed surface colour and height.

        These materials are specific to this simulator, not a trained real-world
        recognizer. Sample only projected lidar returns, never the whole image
        rectangle (which may contain road or another object). Abstain outside
        the camera, on sparse/ambiguous evidence, and on unsupported fixtures.
        Scores describe evidence agreement, not calibrated probabilities.
        """
        unknown = ('unknown_obstacle', 0.5)
        points = np.asarray(box['_points'], float)
        points = points[np.isfinite(points).all(axis=1)]
        if not len(points):
            return unknown
        camera = transform_xyz(points, self.translation, self.quaternion)
        camera = camera[np.isfinite(camera).all(axis=1) & (camera[:, 2] > .1)]
        if not len(camera):
            return unknown
        pixels = camera @ self.k.T
        uv = np.rint(pixels[:, :2] / pixels[:, 2:3]).astype(int)
        h, w = self.rgb.shape[:2]
        valid = (uv[:, 0] >= 1) & (uv[:, 0] < w-1) & (uv[:, 1] >= 1) & (uv[:, 1] < h-1)
        # Partial objects may still have useful visible surface evidence. Sparse
        # targets are accepted only with the stronger orange-component check below.
        if not valid.any() or valid.mean() < .2:
            return unknown
        uv = np.unique(uv[valid], axis=0)
        offsets = np.array([[x, y] for x in (-1, 0, 1) for y in (-1, 0, 1)])
        uv = np.unique((uv[:, None, :] + offsets).reshape(-1, 2), axis=0)
        rgb = self.rgb[uv[:, 1], uv[:, 0]].astype(float)
        r, g, b = rgb.T
        bright = np.max(rgb, axis=1) > 25
        # Ratios tolerate common shading, but not arbitrary materials/lighting.
        masks = {
            'cone': bright & (r > 1.25*g) & (g > .25*r) & (b < .25*r),
            'box': bright & (r > 1.2*g) & (g > .25*r) & (b >= .25*r) & (b < .65*r),
            'barrel': bright & (g > 2*r) & (g > 1.25*b) & (b > .3*g),
            'person': bright & (b > 1.7*r) & (b > 1.25*g) & (g > .22*b),
        }
        votes = sorted(((float(mask.mean()), label) for label, mask in masks.items()), reverse=True)
        agreement, label = votes[0]
        coloured = sum(v for v,_ in votes)
        # Neutral legs, heads and shading should not outvote consistent clothing.
        # Conflicting coloured surfaces still require abstention.
        required = .15 if label == 'person' else .25
        if agreement < required or agreement/max(coloured, 1e-9) < .8:
            return unknown
        height = box['_height']
        limits = {'cone': (.06, .75), 'box': (.06, 1.4),
                  'barrel': (.06, 1.3), 'person': (.75, 2.2)}
        if not limits[label][0] <= height <= limits[label][1]:
            return unknown
        if len(points) < 3:
            if label != 'cone' or agreement < .6:
                return unknown
            # A lone range return is not enough to invent an obstacle. Require
            # an independently visible connected orange region at that projection.
            if not hasattr(self, '_orange_components'):
                from scipy.ndimage import label as connected_labels
                r0,g0,b0 = self.rgb.astype(float).transpose(2,0,1)
                orange = (r0 > 25) & (r0 > 1.25*g0) & (g0 > .25*r0) & (b0 < .25*r0)
                components, _ = connected_labels(orange)
                self._orange_components = components, np.bincount(components.ravel())
            components, sizes = self._orange_components
            labels = components[uv[:,1],uv[:,0]]
            if not any(v and sizes[v] >= 6 for v in labels):
                return unknown
        return label, min(.95, .5 + .45*agreement)
