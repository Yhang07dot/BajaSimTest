"""Camera evidence for simulator traffic fixtures; no scene or truth inputs.

Read red-lamp/housing structure and seven-segment sign digits. These visual
priors match the simulator, not arbitrary real traffic signs. Unsupported
states, numbers, tiny or unreadable views must remain unknown.
"""
import numpy as np
from scipy.ndimage import label, find_objects

from .geometry import transform_xyz


UNKNOWN = ('unknown_obstacle', .5)
SEGMENTS = {
    '0':{0,1,2,3,4,5}, '1':{4,5}, '2':{0,2,3,5,6},
    '3':{0,3,4,5,6}, '4':{1,4,5,6}, '5':{0,1,3,4,6},
    '6':{0,1,2,3,4,6}, '7':{0,4,5}, '8':set(range(7)),
    '9':{0,1,3,4,5,6},
}
DIGITS = tuple(SEGMENTS)
PATTERNS = np.array([[i in SEGMENTS[d] for i in range(7)] for d in DIGITS],float)


def fixture_roi(box, rgb, k, translation, quaternion):
    """Crop an observed elevated fixture's head, not its ground-level pole."""
    points = np.asarray(box['_points'],float)
    if len(points) < 3 or not 1.9 <= box['_height'] <= 3.6:
        return None
    low, high = points.min(axis=0), points.max(axis=0)
    if max((high-low)[:2]) > 1.5:
        return None
    ground = high[2]-box['_height']
    z0, z1 = ground+1.8, high[2]+.15
    if z1 <= z0:
        return None
    corners = np.array([[x,y,z] for x in (low[0]-.12,high[0]+.12)
                        for y in (low[1]-.12,high[1]+.12) for z in (z0,z1)])
    camera = transform_xyz(corners,translation,quaternion)
    if (camera[:,2] <= .1).any():
        return None
    pixel = camera @ np.asarray(k).reshape(3,3).T
    uv = pixel[:,:2]/pixel[:,2:3]
    lo, hi = np.floor(uv.min(axis=0)).astype(int), np.ceil(uv.max(axis=0)).astype(int)
    h,w = rgb.shape[:2]
    a,b = np.maximum(lo,[0,0]), np.minimum(hi,[w,h])
    if (b-a < 10).any() or np.prod(b-a)/max(1,np.prod(hi-lo)) < .7:
        return None
    return rgb[a[1]:b[1],a[0]:b[0]]


def _fraction(mask, cx, cy, width, height):
    h,w = mask.shape
    x0,x1 = max(0,int(np.ceil(cx-width/2))), min(w,int(np.floor(cx+width/2))+1)
    y0,y1 = max(0,int(np.ceil(cy-height/2))), min(h,int(np.floor(cy+height/2))+1)
    if x0 >= x1 or y0 >= y1:
        return None
    return float(mask[y0:y1,x0:x1].mean())


def read_digits(dark):
    """Decode two seven-segment digits in a normalized circular-sign face."""
    h,w = dark.shape
    if min(h,w) < 24:
        return None
    # Order: top, upper-left, lower-left, bottom, lower-right, upper-right, middle.
    positions = [(0,-.2083),(-.0781,-.1042),(-.0781,.1042),(0,.2083),
                 (.0781,.1042),(.0781,-.1042),(0,0)]
    candidates = []
    offsets = np.linspace(-.06,.06,13)
    for shift_x,shift in ((x,y) for x in offsets for y in offsets):
        text, scores = '', []
        for centre in (.3542,.6458):
            values = []
            for i,(x,y) in enumerate(positions):
                horizontal = i in (0,3,6)
                values.append(_fraction(dark,(centre+x+shift_x)*w,(.5+y+shift)*h,
                                        (.10 if horizontal else .02)*w,
                                        (.02 if horizontal else .12)*h))
            if any(v is None for v in values):
                break
            values = np.asarray(values)
            agreement = np.mean(PATTERNS*values+(1-PATTERNS)*(1-values),axis=1)
            fits = sorted(zip(agreement,DIGITS), reverse=True)
            if fits[0][0] < .75 or fits[0][0]-fits[1][0] < .10:
                break
            text += fits[0][1]
            scores.append(fits[0][0])
        if len(text) == 2:
            candidates.append((min(scores),text))
    if not candidates:
        return None
    candidates.sort(reverse=True)
    if any(text != candidates[0][1] and score > candidates[0][0]-.05 for score,text in candidates):
        return None
    return candidates[0][1], candidates[0][0]


def classify_fixture_roi(rgb):
    if rgb is None or min(rgb.shape[:2]) < 10:
        return UNKNOWN
    r,g,b = rgb.astype(float).transpose(2,0,1)
    red = (r > 40) & (r > 2*g) & (r > 2*b)
    dark = np.maximum.reduce([r,g,b]) < 80
    # Shaded white sign faces render as mid-gray, unlike the dark digits/housing.
    white = (np.minimum.reduce([r,g,b]) > 90) & (np.maximum.reduce([r,g,b])-np.minimum.reduce([r,g,b]) < 55)
    components,_ = label(red)
    objects = find_objects(components)
    # Perspective/occlusion can split a red rim into two side arcs. Merge only
    # vertically overlapping nearby arcs, then still demand face + digit evidence.
    substantial = [s for s in objects if s is not None and np.count_nonzero(red[s]) >= 4]
    substantial = sorted(substantial,key=lambda s:np.count_nonzero(red[s]),reverse=True)[:8]
    sign_regions = list(substantial)
    for i,a in enumerate(substantial):
        for b in substantial[i+1:]:
            overlap = min(a[0].stop,b[0].stop)-max(a[0].start,b[0].start)
            height = min(a[0].stop-a[0].start,b[0].stop-b[0].start)
            gap = max(a[1].start,b[1].start)-min(a[1].stop,b[1].stop)
            if overlap > .6*height and 0 <= gap < height:
                sign_regions.append((slice(min(a[0].start,b[0].start),max(a[0].stop,b[0].stop)),
                                     slice(min(a[1].start,b[1].start),max(a[1].stop,b[1].stop))))
    seen = set()
    for ys,xs in sign_regions:
        bounds = (ys.start,ys.stop,xs.start,xs.stop)
        if bounds in seen:
            continue
        seen.add(bounds)
        height,width = ys.stop-ys.start,xs.stop-xs.start
        if min(height,width) < 24 or not .5 <= width/height <= 1.8:
            continue
        inner = white[ys,xs]
        yy,xx = np.mgrid[:height,:width]
        ellipse = ((xx-width/2)/(.36*width))**2+((yy-height/2)/(.36*height))**2 < 1
        if inner[ellipse].mean() > .45:
            decoded = read_digits(dark[ys,xs])
            if decoded is not None and decoded[0] == '20':
                return 'speed_limit_20', min(.95,.6+.35*decoded[1])
    for index,region in enumerate(objects,1):
        if region is None:
            continue
        ys,xs = region
        height,width = ys.stop-ys.start,xs.stop-xs.start
        area = np.count_nonzero(components[region] == index)
        if area < 4 or not .5 <= width/max(height,1) <= 1.8:
            continue
        # A bright red lamp with a dark, vertically elongated housing below.
        # White circular signs, isolated red spots and unlit/green lamps fail.
        if min(height,width) < 3 or r[region][components[region] == index].max() < 90:
            continue
        cx,cy = (xs.start+xs.stop)/2,(ys.start+ys.stop)/2
        y0,y1 = int(cy+.75*height),int(cy+2.8*height)
        x0,x1 = int(cx-.65*width),int(cx+.65*width)
        h,w = dark.shape
        if x0 < 0 or y0 < 0 or x1 > w or y1 > h or y1 <= y0 or x1 <= x0:
            continue
        if dark[y0:y1,x0:x1].mean() >= .7 and white[y0:y1,x0:x1].mean() < .1:
            return 'traffic_light_red', .8
    return UNKNOWN


def classify_fixture(box, rgb, k, translation, quaternion):
    return classify_fixture_roi(fixture_roi(box,rgb,k,translation,quaternion))
