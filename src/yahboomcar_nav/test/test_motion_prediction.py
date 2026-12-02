"""Synthetic scans with a translating robot and a compact crossing target."""
from types import SimpleNamespace

import numpy as np
import pytest

from yahboomcar_nav.motion_prediction import clusters, intersects, update


def observe(center):
    angles = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    projection = rays @ center
    discriminant = projection**2 - (center @ center - 0.09**2)
    ranges = np.full(angles.size, np.inf)
    visible = (projection > 0) & (discriminant >= 0)
    ranges[visible] = projection[visible] - np.sqrt(discriminant[visible])
    return clusters(SimpleNamespace(ranges=ranges, angle_min=angles[0],
                                    angle_increment=angles[1]-angles[0],
                                    range_min=0.05, range_max=8.0))


@pytest.mark.parametrize('lateral_velocity,conflict', [(-0.65, True), (0.65, False), (0, False)])
def test_crossing(lateral_velocity, conflict):
    tracks = []
    for step in range(6):
        stamp = step/10
        robot = np.array([stamp*0.24, 0])
        center = np.array([0.42, 0.80 + lateral_velocity*stamp])
        detections = [(p+robot, r) for p, r in observe(center-robot)]
        assert len(detections) == 1
        tracks = update(tracks, detections, stamp)
    pose = np.r_[robot, 0]
    assert intersects(tracks, stamp, pose, 0.24, 0) == conflict
    assert not intersects(tracks, stamp+0.5, pose, 0.24, 0)
    if not lateral_velocity:
        assert not tracks[0].moving()


def test_scan_seam():
    assert len(observe(np.array([-1.0, 0.]))) == 1
