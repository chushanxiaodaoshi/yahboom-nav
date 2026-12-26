"""Compact lidar clusters, constant-velocity tracking and differential-drive prediction."""
from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np


def cluster_beams(scan):
    ranges = np.asarray(scan.ranges)
    indices = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min)
                             & (ranges <= min(scan.range_max, 3.0)))
    if not len(indices):
        return []
    angles = scan.angle_min + indices * scan.angle_increment
    points = ranges[indices, None] * np.column_stack((np.cos(angles), np.sin(angles)))
    # 允许中间漏掉一束，但相邻有效点相距超过 13 cm 就分成两簇。
    breaks = ((np.diff(indices) > 2) |
              (np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.13))
    groups = np.split(indices, np.flatnonzero(breaks) + 1)
    # A compact target can straddle the seam of a full revolution.
    seam = (len(ranges) - indices[-1] + indices[0]) * abs(scan.angle_increment)
    if (len(groups) > 1 and abs(len(ranges)*abs(scan.angle_increment)-2*math.pi) < 0.08
            and seam < 0.05 and np.linalg.norm(points[0]-points[-1]) < 0.13):
        groups[0] = np.concatenate((groups.pop(), groups[0]))
    detections = []
    for beams in groups:
        group = points[np.searchsorted(indices, beams)]
        if len(group) >= 3:
            center = group.mean(axis=0)
            radius = float(np.linalg.norm(group-center, axis=1).max())
            if radius <= 0.40:
                # Estimate a half-width from visible returns. An 8 cm box
                # need not occupy a 16 cm diameter in global planning.
                detections.append((center, max(0.04, radius), beams))
    return detections


def clusters(scan):
    return [(p, r) for p, r, _ in cluster_beams(scan)]


def tracked_beams(scan, origin, rotation, tracks, stamp):
    groups = cluster_beams(scan)
    # 先把各帧的中心变到 odom 坐标系，避免小车自身转向时把静止物体判成运动目标。
    detections = [(origin + rotation @ p, r) for p, r, _ in groups]
    tracks = update(tracks, detections, stamp)
    # The tracker stores the measured centre unchanged. Suppress only the
    # associated beams, never a disk that could also contain a nearby wall.
    moving = {tuple(t.position) for t in tracks if t.stamp == stamp and t.moving()}
    mask = np.zeros(len(scan.ranges), dtype=bool)
    for (center, _), (_, _, beams) in zip(detections, groups):
        if tuple(center) in moving:
            mask[beams] = True
    return tracks, mask


@dataclass
class Track:
    position: np.ndarray
    velocity: np.ndarray
    radius: float
    stamp: float
    first_seen: float
    history: deque = field(default_factory=deque)
    confirmed: bool = False

    def __post_init__(self):
        self.history.append((self.stamp, self.position))

    def observe(self, center, radius, stamp):
        self.position, self.radius, self.stamp = center, radius, stamp
        self.history.append((stamp, center))
        while self.history[0][0] < stamp-0.65:
            self.history.popleft()
        self.confirmed = False
        if len(self.history) < 4 or stamp-self.history[0][0] < 0.28:
            return
        times = np.array([t for t, _ in self.history])
        points = np.array([p for _, p in self.history])
        # 时间减去均值后，分别对 x、y 做直线拟合，斜率就是两个方向的速度。
        times -= times.mean()
        self.velocity = (times @ points) / (times @ times)
        speed = np.linalg.norm(self.velocity)
        if not 0.12 <= speed <= 2.0:
            return
        # Require sustained progress in both halves of the recent window.
        # One jump when a wall edge changes shape cannot establish motion.
        direction = self.velocity / speed
        middle = np.argmin(abs(times))
        along = (points-points[0]) @ direction
        # 沿拟合方向检查前后两段的位移，再用二维残差排除左右跳动的点簇。
        residual = points-points.mean(axis=0)-times[:, None]*self.velocity
        self.confirmed = (along[-1] >= 0.07 and along[middle] >= 0.02
                          and along[-1]-along[middle] >= 0.02
                          and np.sqrt(np.mean(np.sum(residual**2, axis=1))) <= 0.035)

    def moving(self):
        return self.confirmed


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
    # 按预测位置与观测中心的距离从小到大配对，每条轨迹和每个点簇最多用一次。
    used_tracks, used_centers = set(), set()
    for _, i, j in sorted(pairs):
        if i in used_tracks or j in used_centers:
            continue
        track = tracks[i]
        center, radius = detections[j]
        track.observe(center, radius, stamp)
        used_tracks.add(i)
        used_centers.add(j)
    tracks.extend(Track(p, np.zeros(2), r, stamp, stamp)
                  for j, (p, r) in enumerate(detections) if j not in used_centers)
    return tracks


HORIZON = 1.5


def first_conflict(tracks, now, pose, speed, turn):
    times = np.linspace(0, HORIZON, 16)
    # Exact constant-twist arc, including straight travel and reverse.
    half_angle = turn*times/2
    travel = speed*times*np.sinc(half_angle/np.pi)
    headings = pose[2]+half_angle
    path = pose[:2] + travel[:, None]*np.column_stack((np.cos(headings), np.sin(headings)))
    for track in tracks:
        age = now-track.stamp
        if 0 <= age <= 0.45 and track.moving():
            # 先补上观测到当前的时间差，再逐时刻比较双方位置，区分错时通过和同时相遇。
            future = track.position + (age+times[:, None])*track.velocity
            # Chassis half-diagonal plus clearance for lidar centroid error.
            # Keep the original conservative minimum for the velocity gate.
            if np.any(np.linalg.norm(path-future, axis=1) <= 0.23 + max(0.08, track.radius)):
                return track
    return None


class PersistentReturns:
    """Mark stationary returns in odom while leaving clearing rays intact."""

    def __init__(self):
        self.history = deque(maxlen=32)

    def mask(self, points, stamp):
        from scipy.spatial import cKDTree

        if self.history and (stamp <= self.history[-1][0] or stamp - self.history[-1][0] > 0.45):
            self.history.clear()
        while self.history and stamp - self.history[0][0] > 0.85:
            self.history.popleft()
        self.history.append((stamp, cKDTree(points)))
        keep = np.ones(len(points), dtype=bool)
        # Require spatial support at two earlier times. Never turn a
        # suppressed hit into an infinite ray through a real obstacle.
        # 两次历史查询都在 6.5 cm 内找到近邻，才把该点交给全局障碍层标记。
        for age in (0.25, 0.60):
            tree = next((tree for t, tree in reversed(self.history) if stamp - t >= age), None)
            if tree is None:
                return np.zeros(len(points), dtype=bool)
            distances, _ = tree.query(points, distance_upper_bound=0.065)
            keep &= np.isfinite(distances)
        return keep
