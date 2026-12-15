"""Read fixture evidence, rejecting alternate states/numbers and blank signs."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/algorithms/baja_demo_perception'))
from baja_demo_perception.fixtures import classify_fixture_roi


def light(red=True, housing=True):
    image = np.full((130,100,3),[210,230,245],np.uint8)
    if housing:
        image[20:120,30:70] = [25,25,25]
    yy,xx = np.mgrid[:130,:100]
    for y,colour in [(40,[150,5,5] if red else [20,3,3]),
                     (67,[55,50,0]),(94,[0,25,0] if red else [5,170,5])]:
        image[(xx-50)**2+(yy-y)**2<9**2] = colour
    return image


def sign(text='20',shade=1.):
    image = np.full((120,120,3),[210,230,245],np.uint8)
    yy,xx = np.mgrid[:120,:120]
    image[(xx-60)**2+(yy-60)**2<=45**2] = [150,5,5]
    image[(xx-60)**2+(yy-60)**2<=37**2] = np.array([125,125,125])*shade
    # Draw physical strokes independently, in the conventional seven-segment layout.
    active = {'2':('top','upper_right','middle','lower_left','bottom'),
              '3':('top','upper_right','middle','lower_right','bottom'),
              '0':('top','upper_left','lower_left','bottom','lower_right','upper_right')}
    strokes = {'top':(0,-.2,.14,.03),'middle':(0,0,.14,.03),'bottom':(0,.2,.14,.03),
               'upper_left':(-.075,-.1,.03,.18),'lower_left':(-.075,.1,.03,.18),
               'upper_right':(.075,-.1,.03,.18),'lower_right':(.075,.1,.03,.18)}
    for digit,offset in zip(text,(-.14,.14)):
        for name in active[digit]:
            x,y,w,h=strokes[name]
            cx,cy=60+(offset+x)*90/.96,60+y*90/.96
            image[(np.abs(xx-cx)<=w*90/.96/2)&(np.abs(yy-cy)<=h*90/.96/2)] = [8,8,8]
    return image


def test_red_light_needs_lamp_and_dark_housing_and_does_not_call_green_red():
    assert classify_fixture_roi(light())[0] == 'traffic_light_red'
    assert classify_fixture_roi(light(red=False))[0] == 'unknown_obstacle'
    assert classify_fixture_roi(light(housing=False))[0] == 'unknown_obstacle'


@pytest.mark.parametrize('shade',[.8,1.])
def test_limit_sign_requires_decoded_twenty_not_merely_a_red_circle(shade):
    assert classify_fixture_roi(sign(shade=shade))[0] == 'speed_limit_20'
    assert classify_fixture_roi(sign('30',shade))[0] == 'unknown_obstacle'
    assert classify_fixture_roi(sign('',shade))[0] == 'unknown_obstacle'


def test_tiny_and_missing_fixture_views_abstain():
    assert classify_fixture_roi(None)[0] == 'unknown_obstacle'
    assert classify_fixture_roi(sign()[::8,::8])[0] == 'unknown_obstacle'


def test_split_rim_can_be_read_but_still_needs_the_number():
    for text,expected in [('20','speed_limit_20'),('','unknown_obstacle')]:
        image = sign(text)
        red = (image[:,:,0]>2*image[:,:,1].astype(float)) & (image[:,:,0]>2*image[:,:,2].astype(float))
        gap = np.zeros(red.shape,bool)
        gap[:26,57:64] = True
        gap[95:,57:64] = True
        image[red & gap] = [210,230,245]
        assert classify_fixture_roi(image)[0] == expected
