"""Local scan tracking against a fixed occupancy grid, seeded by /initialpose."""
import math
import time

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates, maximum_filter
from scipy.optimize import least_squares
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformBroadcaster, TransformListener, TransformException
from .relocalize import yaw
from .scan_deskew import beam_offsets, compensate


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0]+c*b[0]-s*b[1], a[1]+s*b[0]+c*b[1], a[2]+b[2]])


def inverse(p):
    return compose([0, 0, -p[2]], -np.array([p[0], p[1], 0]))


class Fields:
    def __init__(self, grid, resolution):
        self.grid = grid
        self.res = resolution
        occupied = grid >= 65
        self.levels = [(distance_transform_edt(~occ)*resolution*scale, scale)
                       for occ, scale in [(maximum_filter(occupied, 2)[::2, ::2], 2),
                                          (occupied, 1)]]

    def track(self, prior, points):
        def distances(p, field, scale):
            c, s = math.cos(p[2]), math.sin(p[2])
            x, y = points.T
            coordinates = np.array([p[1]+s*x+c*y, p[0]+c*x-s*y]) / (self.res*scale)-0.5
            return map_coordinates(field, coordinates, order=1, mode='constant', cval=1.)

        delta = np.zeros(3)
        bound = np.array([0.14, 0.14, 0.14])
        for field, scale in self.levels:
            def residual(delta):
                return np.r_[distances(prior+delta, field, scale), 2.0*delta]
            fit = least_squares(residual, delta, bounds=(-bound, bound),
                                loss='soft_l1', f_scale=0.08, max_nfev=12)
            # Carry the bounded solution directly into the finer level.
            delta = fit.x
        p = prior + delta
        col, row = np.floor(p[:2]/self.res).astype(int)
        if not (0 <= row < self.grid.shape[0] and 0 <= col < self.grid.shape[1]
                and self.grid[row, col] == 0):
            return None
        return p if np.mean(distances(p, *self.levels[-1]) < 0.14) >= 0.55 else None


class Tracker(Node):
    def __init__(self):
        super().__init__('field_tracker')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.fields = self.offset = self.scan = self.seed = None
        self.good = -math.inf
        self.scan_period = self.declare_parameter('legacy_scan_period', 0.0).value
        self.scan_end_index = self.declare_parameter('legacy_scan_end_index', 0).value
        self.scan_end_delay = self.declare_parameter('legacy_scan_end_delay', 0.0).value
        if not (0 <= self.scan_period <= 0.30 and 0 <= self.scan_end_delay <= 0.05
                and 0 <= self.scan_end_index < 360):
            raise ValueError('Invalid legacy scan timing parameters')
        self.raw_cloud = self.create_publisher(PointCloud2, '/scan_tracking_raw', 5)
        self.corrected_cloud = self.create_publisher(PointCloud2, '/scan_deskewed', 5)
        self.create_subscription(OccupancyGrid, '/map', self.set_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.set_seed, 10)
        self.create_subscription(LaserScan, '/scan_nav', self.receive_scan, qos_profile_sensor_data)
        self.output = self.create_publisher(Twist, '/cmd_vel_checked_input', 1)
        self.create_subscription(Twist, '/cmd_vel_localized_input', self.command, 1)
        self.create_timer(0.05, self.tick)

    def command(self, msg):
        self.output.publish(msg if time.monotonic()-self.good < 0.6 else Twist())

    def receive_scan(self, msg):
        if self.scan is None:
            self.scan = msg

    def set_map(self, msg):
        p = msg.info.origin
        self.origin = [p.position.x, p.position.y, yaw(p.orientation)]
        self.fields = Fields(np.asarray(msg.data).reshape(msg.info.height,msg.info.width),
                             msg.info.resolution)
        self.offset = None
        self.good = -math.inf

    def set_seed(self, msg):
        if msg.header.frame_id == 'map':
            p = msg.pose.pose
            self.seed = [p.position.x, p.position.y, yaw(p.orientation)]
            self.good = -math.inf

    def odom_at(self, stamp):
        t = self.buffer.lookup_transform('odom', 'base_footprint', stamp).transform
        return np.array([t.translation.x, t.translation.y, yaw(t.rotation)])

    def tick(self):
        if time.monotonic()-self.good >= 0.6:
            self.output.publish(Twist())
        scan = self.scan
        if scan is None or self.fields is None or (self.offset is None and self.seed is None):
            self.scan = None
            return
        stamp = Time.from_msg(scan.header.stamp)
        now = self.get_clock().now()
        if abs((now-stamp).nanoseconds) > 400_000_000:
            self.scan = None
            return
        ranges = np.asarray(scan.ranges)
        idx = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min) &
                             (ranges <= min(6., scan.range_max)))
        if len(idx) < 25:
            self.scan = None
            return
        offsets = beam_offsets(idx, len(ranges), scan.time_increment,
                               self.scan_period, self.scan_end_index, self.scan_end_delay)
        first, last = float(offsets.min()), float(offsets.max())
        reference = (first + last) / 2
        reference_stamp = stamp + Duration(seconds=reference)
        try:
            laser = self.buffer.lookup_transform(
                'base_footprint', scan.header.frame_id, reference_stamp).transform
            odom = self.odom_at(reference_stamp)
            if first != last:
                knots = np.linspace(first, last, math.ceil((last - first) / 0.025) + 1)
                poses = np.array([self.odom_at(stamp + Duration(seconds=float(t)))
                                  for t in knots])
            else:
                self.get_logger().warning(
                    'No beam timing; using uncompensated scans',
                    throttle_duration_sec=10.)
        except TransformException:
            # The EKF may not have reached the end of the scan yet.
            return
        self.scan = None
        if self.seed is not None:
            self.offset = compose(self.seed, inverse(odom))
            self.seed = None
        angles = scan.angle_min + idx * scan.angle_increment + yaw(laser.rotation)
        raw = np.column_stack((ranges[idx] * np.cos(angles) + laser.translation.x,
                               ranges[idx] * np.sin(angles) + laser.translation.y))
        points = compensate(raw, offsets, knots, poses, odom) if first != last else raw
        header = Header(stamp=reference_stamp.to_msg(), frame_id='base_footprint')
        for publisher, cloud in ((self.raw_cloud, raw), (self.corrected_cloud, points)):
            if publisher.get_subscription_count():
                publisher.publish(create_cloud_xyz32(
                    header, np.column_stack((cloud, np.full(len(cloud), laser.translation.z)))))
        points = points[np.linspace(0, len(points) - 1, min(96, len(points)), dtype=int)]
        prior = compose(inverse(self.origin), compose(self.offset, odom))
        # Bad sensor geometry or a failed least-squares step invalidates this
        # scan. Keep the node alive to process a fresh observation.
        if not (np.isfinite(prior).all() and np.isfinite(points).all()):
            self.good = -math.inf
            self.output.publish(Twist())
            self.get_logger().warning('Nonfinite scan geometry or odometry', throttle_duration_sec=2.)
            return
        try:
            pose = self.fields.track(prior, points)
        except (ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
            self.good = -math.inf
            self.output.publish(Twist())
            self.get_logger().error(f'Scan fitting failed: {exc}', throttle_duration_sec=2.)
            return
        if pose is None:
            return
        self.good = time.monotonic()
        self.offset = compose(compose(self.origin, pose), inverse(odom))
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = 'map','odom'
        msg.header.stamp = (reference_stamp + Duration(seconds=0.3)).to_msg()
        msg.transform.translation.x, msg.transform.translation.y = self.offset[:2]
        msg.transform.rotation.z = math.sin(self.offset[2]/2)
        msg.transform.rotation.w = math.cos(self.offset[2]/2)
        self.broadcaster.sendTransform(msg)


def main():
    rclpy.init()
    node = Tracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
