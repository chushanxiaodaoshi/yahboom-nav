import numpy as np
import pytest

from yahboomcar_nav.motion_guard import region_scale

CONFIG = dict(rotation_margin=0.01, trigger_points=5, stop_end_margin=0.05,
              stop_side_margin=0.01, slow_end_margin=0.10, slow_side_margin=0.03,
              slowdown_ratio=0.4)


@pytest.mark.parametrize('v,w,x,y,count,scale', [
    (0, 1, .159, 0, 5, 0), (0, -1, -.159, 0, 5, 0),
    (0, 1, 0, .109, 5, 0), (0, 1, .17, .10, 5, 1),
    (.15, 0, .19, 0, 5, 0), (.15, 0, -.19, 0, 5, 1),
    (-.15, 0, -.19, 0, 5, 0), (-.15, 0, .19, 0, 5, 1),
    (-.15, 0, -.23, 0, 5, .4), (.15, 0, 0, -.12, 5, .4),
    (.15, 0, .19, 0, 4, 1), (.15, 1, .50, 0, 0, 0),
])
def test_zones(v, w, x, y, count, scale):
    points = np.tile([x, y], (count, 1))
    assert region_scale(points, v, w, CONFIG)[0] == scale
