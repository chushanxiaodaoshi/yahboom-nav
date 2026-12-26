"""Stationary 2D scan-to-map relocalization with ambiguity rejection."""

import math
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.ndimage import distance_transform_edt

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angular_distance(a, b):
    return np.abs((a - b + np.pi) % (2 * np.pi) - np.pi)


class MapMatcher:
    def __init__(self, grid, resolution):
        self.grid = grid
        self.resolution = resolution
        self.distances = distance_transform_edt(grid < 65) * resolution

    def score(self, poses, scans):
        x, y, angle = poses.T
        cos, sin = np.cos(angle)[:, None], np.sin(angle)[:, None]
        scores = []
        for points in scans:
            px, py = points.T
            col = np.floor((x[:, None] + cos * px - sin * py) / self.resolution).astype(int)
            row = np.floor((y[:, None] + sin * px + cos * py) / self.resolution).astype(int)
            valid = ((row >= 0) & (row < self.grid.shape[0]) &
                     (col >= 0) & (col < self.grid.shape[1]))
            rows, cols = np.nonzero(valid)
            distances = self.distances[row[valid], col[valid]]
            # 落在地图外的点得零分，仍计入分母，避免仅凭少数落在墙边的点得到高分。
            hits = np.zeros(valid.shape)
            hits[rows, cols] = np.exp(-0.5 * (distances / 0.10) ** 2)
            scores.append(hits.mean(axis=1))
        return np.stack(scores)

    def match(self, scans):
        # 先在空闲区域约每 20 cm 取一点，每点尝试 24 个朝向，间隔 15°。
        stride = max(1, round(0.20 / self.resolution))
        row, col = np.nonzero(self.grid[::stride, ::stride] == 0)
        if not len(row) or not np.any(self.grid >= 65):
            return None
        xy = (np.column_stack((col, row)) * stride + 0.5) * self.resolution
        angles = np.arange(24) * np.pi / 12
        poses = np.column_stack((np.repeat(xy, len(angles), axis=0), np.tile(angles, len(xy))))
        scores = np.concatenate([
            self.score(poses[i:i + 768], scans).mean(axis=0)
            for i in range(0, len(poses), 768)
        ])
        # 合并位置和朝向都接近的候选，避免集中搜索同一个角落而漏掉其他相似位置。
        seeds = []
        for index in np.argsort(scores)[::-1]:
            pose = poses[index]
            if all(np.linalg.norm(pose[:2] - seed[:2]) >= 0.30 or
                   angular_distance(pose[2], seed[2]) >= np.deg2rad(25) for seed in seeds):
                seeds.append(pose)
                if len(seeds) == 12:
                    break

        # 在每个候选附近以一格和 3° 为步长细搜，再剔除越界或落在非空闲格的位姿。
        d = np.arange(-2, 3) * self.resolution
        da = np.deg2rad(np.arange(-3, 4) * 3)
        offsets = np.stack(np.meshgrid(d, d, da), axis=-1).reshape(-1, 3)
        poses = (np.asarray(seeds)[:, None, :] + offsets).reshape(-1, 3)
        rows = np.floor(poses[:, 1] / self.resolution).astype(int)
        cols = np.floor(poses[:, 0] / self.resolution).astype(int)
        inside = ((rows >= 0) & (rows < self.grid.shape[0]) &
                  (cols >= 0) & (cols < self.grid.shape[1]))
        poses = poses[inside][self.grid[rows[inside], cols[inside]] == 0]
        if not len(poses):
            return None
        per_scan = self.score(poses, scans)
        average = per_scan.mean(axis=0)
        best = np.argmax(average)
        pose = poses[best]
        distinct = ((np.linalg.norm(poses[:, :2] - pose[:2], axis=1) >= 0.35) |
                    (angular_distance(poses[:, 2], pose[2]) >= np.deg2rad(30)))
        # 按三帧平均分选出最优位姿。每帧都要达到 0.48 分，且比其余相距较远的候选高出至少 0.07 分。
        if per_scan[:, best].min() < 0.48:
            return None
        if distinct.any() and np.any(per_scan[:, best] - per_scan[:, distinct].max(axis=1) < 0.07):
            return None
        return pose


class Relocalizer(Node):
    def __init__(self):
        super().__init__('scan_relocalizer')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.set_map, latched)
        self.create_subscription(Odometry, '/odom', self.set_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_nav', self.add_scan, qos_profile_sensor_data)
        self.active_goals = {}
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_path'):
            self.create_subscription(GoalStatusArray, f'/{action}/_action/status',
                                     lambda msg, name=action: self.set_status(name, msg), latched)
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.auto_pending = True
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.pose_set, 10)
        self.create_service(Trigger, '/relocalize_from_scan', self.request_match)
        self.map = None
        self.odom = None
        self.scans = []
        self.started = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.create_timer(0.1, self.tick)

    def set_map(self, msg):
        self.map = msg

    def pose_set(self, _msg):
        # An operator-provided estimate always takes precedence at startup.
        if self.auto_pending or getattr(self, 'matching_at_startup', False):
            self.auto_pending = False
            self.matching_at_startup = False
            if self.started is not None:
                self.finish('已有定位输入，取消启动匹配')

    def set_status(self, action, msg):
        self.active_goals[action] = any(
            status.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                              GoalStatus.STATUS_CANCELING) for status in msg.status_list)

    def set_odom(self, msg):
        self.odom = msg
        self.odom_received = time.monotonic()
        if self.started is not None and not self.stationary():
            self.finish('小车在移动或导航，重定位已取消')

    def stationary(self):
        if self.odom is None or time.monotonic() - self.odom_received > 0.4:
            return False
        speed = self.odom.twist.twist
        return (not any(self.active_goals.values()) and
                math.hypot(speed.linear.x, speed.linear.y) < 0.025 and
                abs(speed.angular.z) < 0.06)

    def request_match(self, _request, response):
        if (self.started is not None or self.pending is not None or
                self.map is None or not self.stationary()):
            response.message = '需要地图和新鲜里程计，请取消目标并停车后再试'
            return response
        self.scans.clear()
        self.auto_pending = False
        self.matching_at_startup = False
        self.started = time.monotonic()
        self.last_scan = 0.0
        response.success = True
        response.message = '开始采集，结果见 scan_relocalizer 终端'
        return response

    def add_scan(self, msg):
        now = time.monotonic()
        if self.started is None or now - self.last_scan < 0.15 or len(self.scans) == 3:
            return
        ranges = np.asarray(msg.ranges)
        index = np.flatnonzero(np.isfinite(ranges) & (ranges >= max(msg.range_min, 0.12))
                              & (ranges <= min(msg.range_max, 6.0)))
        if len(index) < 25 or msg.header.frame_id != 'laser_frame':
            return
        index = index[np.linspace(0, len(index) - 1, min(64, len(index)), dtype=int)]
        angle = msg.angle_min + index * msg.angle_increment
        # 雷达比 base_link 原点靠后约 4.6 mm，偏移量与建图、导航的静态变换一致。
        self.scans.append(np.column_stack((ranges[index] * np.cos(angle) - 0.0046412,
                                           ranges[index] * np.sin(angle))))
        self.last_scan = now

    def finish(self, message):
        self.get_logger().info(message)
        self.started = None
        self.scans.clear()

    def tick(self):
        if (self.auto_pending and self.map is not None and self.stationary()
                and self.publisher.get_subscription_count() >= 2):
            self.request_match(None, Trigger.Response())
            self.matching_at_startup = True
        if self.started is None:
            if self.pending is not None and self.pending.done():
                self.pending = None
            return
        timeout = 3.0 if self.pending is None else 15.0
        if not self.stationary() or time.monotonic() - self.started > timeout:
            self.finish('重定位取消：车体移动、导航仍在运行或扫描超时')
            return
        if len(self.scans) < 3:
            return
        if self.pending is None:
            self.match_map = self.map
            info = self.match_map.info
            grid = np.asarray(self.match_map.data).reshape(info.height, info.width)
            # 后台搜索期间继续检查里程计和导航状态，防止车已开走却发布停车时的位姿。
            self.pending = self.worker.submit(
                lambda grid, resolution, scans: MapMatcher(grid, resolution).match(scans),
                grid, info.resolution, tuple(self.scans))
            return
        if not self.pending.done():
            return
        try:
            result = self.pending.result()
        except Exception as error:
            self.finish(f'扫描匹配失败：{error}')
            return
        finally:
            self.pending = None
        if self.map is not self.match_map:
            self.finish('地图已更新，请重试')
            return
        if result is None:
            self.finish('扫描匹配分数不足或存在多个相似位置，请用 RViz 设置初始位姿')
            return
        x, y, heading = result
        origin = self.match_map.info.origin
        angle = yaw(origin.orientation)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map.header.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        pose = msg.pose.pose
        pose.position.x = origin.position.x + math.cos(angle) * x - math.sin(angle) * y
        pose.position.y = origin.position.y + math.sin(angle) * x + math.cos(angle) * y
        pose.orientation.z = math.sin((heading + angle) / 2)
        pose.orientation.w = math.cos((heading + angle) / 2)
        for axis, variance in ((0, 0.04), (7, 0.04), (35, 0.03)):
            msg.pose.covariance[axis] = variance
        self.publisher.publish(msg)
        self.finish(f'已发布跟踪初始位姿 ({pose.position.x:.2f}, {pose.position.y:.2f})')


def main():
    rclpy.init()
    node = Relocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.worker.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()
