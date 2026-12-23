"""Synthetic scans with a translating robot and a compact crossing target."""
from types import SimpleNamespace

import numpy as np
import pytest

from yahboomcar_nav.motion_prediction import clusters, first_conflict, update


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
    assert (first_conflict(tracks, stamp, pose, 0.24, 0) is not None) == conflict
    assert not first_conflict(tracks, stamp+0.5, pose, 0.24, 0)
    if not lateral_velocity:
        assert not tracks[0].moving()


def test_scan_seam():
    assert len(observe(np.array([-1.0, 0.]))) == 1


@pytest.mark.parametrize('offsets', [[0, .035, -.025, .03, -.03, .03, -.02],
                                     [0, 0, 0, .09, .09, .09, .09]])
def test_stationary_centroid_jitter_or_single_jump(offsets):
    tracks = []
    for step, offset in enumerate(offsets):
        tracks = update(tracks, [(np.array([0.35, offset]), 0.1)], step*0.08)
        assert not any(track.moving() for track in tracks)


def test_persistent_returns_exclude_crossing_and_reset_after_gap():
    from yahboomcar_nav.motion_prediction import PersistentReturns
    history = PersistentReturns()
    for step in range(10):
        points = np.array([[1., 0.02 * (step % 2)], [0.5, 0.8 - 0.1 * step]])
        keep = history.mask(points, step / 10)
        assert not keep[1]
    assert keep[0]
    assert not history.mask(points, 2.0).any()
    assert not history.mask(np.empty((0, 2)), 2.1).any()


@pytest.mark.parametrize('speed', [-0.6, 0.6])
def test_wide_crossing_overlaps_previous_returns(speed):
    from yahboomcar_nav.motion_prediction import PersistentReturns, tracked_beams
    tracks, history = [], PersistentReturns()
    angles = np.linspace(-1., 1., 401)
    wall = angles < -0.85
    for step in range(9):
        stamp = step / 10
        box = abs(np.tan(angles) - speed * (stamp - .4)) < .25
        ranges = np.where(box, 1 / np.cos(angles), np.where(wall, 1.5, np.inf))
        scan = SimpleNamespace(ranges=ranges, angle_min=-1., angle_increment=.005,
                               range_min=.05, range_max=8.)
        tracks, moving = tracked_beams(scan, np.zeros(2), np.eye(2), tracks, stamp)
        valid = wall | box
        points = ranges[valid, None] * np.column_stack((np.cos(angles[valid]),
                                                        np.sin(angles[valid])))
        keep = history.mask(points, stamp)
    assert np.any(keep & box[valid])
    assert np.array_equal(keep & ~moving[valid], wall[valid])


@pytest.mark.parametrize('width', [0.08, 0.26])
def test_measured_box_half_width(width):
    angles = np.deg2rad(np.arange(-180, 180))
    rays = (np.cos(angles) > 0) & (abs(.55 * np.tan(angles)) <= width / 2)
    scan = SimpleNamespace(ranges=np.where(rays, .55 / np.cos(angles), np.inf),
                           angle_min=-np.pi, angle_increment=np.pi / 180,
                           range_min=.12, range_max=8.)
    (_, radius), = clusters(scan)
    assert radius == pytest.approx(width / 2, abs=.01)


def test_small_box_keeps_velocity_gate_clearance():
    from yahboomcar_nav.motion_prediction import Track
    track = Track(np.array([.30, -.1]), np.array([0., .2]), .04, 1., 0., confirmed=True)
    assert first_conflict([track], 1., np.zeros(3), 0., 0.) is track
