"""Planar motion compensation for a scan using time-indexed odometry."""
import numpy as np


def beam_offsets(index, count, increment, period, end_index, end_delay):
    """Return acquisition times relative to the message stamp, in seconds."""
    if np.isfinite(increment) and 0 < increment <= 0.35 / max(1, count - 1):
        return index * increment
    if period > 0 and end_index < count:
        # The MS200 sample publishes increasing ROS angles in reverse
        # hardware order. Include the wrap at the acquisition seam.
        return -end_delay - ((index - end_index) % count) * (period / count)
    # 缺少逐束时间且没有给定扫描周期时，所有束共用消息时间，跟踪器跳过补偿。
    return np.zeros(len(index))


def compensate(points, times, knots, poses, reference):
    """Express beam endpoints in the base frame at the reference pose."""
    x = np.interp(times, knots, poses[:, 0])
    y = np.interp(times, knots, poses[:, 1])
    # 先展开航向角，避免从 179° 到 −179° 的小幅转动被插值成反向转动近一圈。
    yaw = np.interp(times, knots, np.unwrap(poses[:, 2]))
    c, s = np.cos(yaw - reference[2]), np.sin(yaw - reference[2])
    dx, dy = x - reference[0], y - reference[1]
    # 平移差在 odom 坐标系下，先旋到参考时刻的车体坐标系，再与转动后的点相加。
    cr, sr = np.cos(reference[2]), np.sin(reference[2])
    return np.column_stack((
        c * points[:, 0] - s * points[:, 1] + cr * dx + sr * dy,
        s * points[:, 0] + c * points[:, 1] - sr * dx + cr * dy,
    ))
