"""Compact lidar clusters, constant-velocity tracking and differential-drive prediction."""
from dataclasses import dataclass
import math

import numpy as np


def clusters(scan):
    ranges = np.asarray(scan.ranges)
    indices = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min)
                             & (ranges <= min(scan.range_max, 3.0)))
    if not len(indices):
        return []
    angles = scan.angle_min + indices * scan.angle_increment
    points = ranges[indices, None] * np.column_stack((np.cos(angles), np.sin(angles)))
    breaks = ((np.diff(indices) > 2) |
              (np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.13))
    groups = np.split(points, np.flatnonzero(breaks) + 1)
    # A compact target can straddle the seam of a full revolution.
    seam = (len(ranges) - indices[-1] + indices[0]) * abs(scan.angle_increment)
    if (len(groups) > 1 and abs(len(ranges)*abs(scan.angle_increment)-2*math.pi) < 0.08
            and seam < 0.05 and np.linalg.norm(points[0]-points[-1]) < 0.13):
        groups[0] = np.concatenate((groups.pop(), groups[0]))
    detections = []
    for group in groups:
        if len(group) >= 3:
            center = group.mean(axis=0)
            radius = float(np.linalg.norm(group-center, axis=1).max())
            if radius <= 0.40:
                detections.append((center, max(0.08, radius)))
    return detections


@dataclass
class Track:
    position: np.ndarray
    velocity: np.ndarray
    radius: float
    stamp: float
    first_seen: float
    observations: int = 1

    def moving(self):
        return (self.observations >= 3 and self.stamp-self.first_seen >= 0.18
                and 0.12 <= np.linalg.norm(self.velocity) <= 2.0)


def update(tracks, detections, stamp):
    tracks = [t for t in tracks if 0 < stamp-t.stamp <= 0.45]
    pairs = []
    for i, track in enumerate(tracks):
        dt = stamp - track.stamp
        expected = track.position + dt*track.velocity
        for j, (center, radius) in enumerate(detections):
            error = np.linalg.norm(center-expected)
            if error <= min(0.45, 0.08 + 1.8*dt) and abs(radius-track.radius) < 0.15:
                pairs.append((error, i, j))
    used_tracks, used_centers = set(), set()
    for _, i, j in sorted(pairs):
        if i in used_tracks or j in used_centers:
            continue
        track = tracks[i]
        center, radius = detections[j]
        measured = (center-track.position)/(stamp-track.stamp)
        track.velocity = 0.5*(track.velocity+measured)
        track.position, track.radius, track.stamp = center, radius, stamp
        track.observations += 1
        used_tracks.add(i)
        used_centers.add(j)
    tracks.extend(Track(p, np.zeros(2), r, stamp, stamp)
                  for j, (p, r) in enumerate(detections) if j not in used_centers)
    return tracks


HORIZON = 1.5


def intersects(tracks, now, pose, speed, turn):
    times = np.linspace(0, HORIZON, 16)
    # Exact constant-twist arc, including straight travel and reverse.
    half_angle = turn*times/2
    travel = speed*times*np.sinc(half_angle/np.pi)
    headings = pose[2]+half_angle
    path = pose[:2] + travel[:, None]*np.column_stack((np.cos(headings), np.sin(headings)))
    for track in tracks:
        age = now-track.stamp
        if 0 <= age <= 0.45 and track.moving():
            future = track.position + (age+times[:, None])*track.velocity
            # Chassis half-diagonal plus clearance for lidar centroid error.
            if np.any(np.linalg.norm(path-future, axis=1) <= 0.23+track.radius):
                return True
    return False
