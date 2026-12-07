"""Optional colour evidence from calibrated, time-aligned sensor observations."""
import numpy as np

from .geometry import transform_xyz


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
