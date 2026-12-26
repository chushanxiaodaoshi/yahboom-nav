"""Yield to tracked crossing obstacles before the reactive collision monitor."""
from collections import deque
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Point32, PolygonStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .motion_prediction import PersistentReturns, HORIZON, tracked_beams, first_conflict
from .relocalize import yaw


class PredictiveYield(Node):
    def __init__(self):
        super().__init__('predictive_yield')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.tracks = []
        self.persistence = PersistentReturns()
        self.global_scan = self.create_publisher(LaserScan, '/scan_persistent', 5)
        self.pending = deque(maxlen=12)
        self.last_scan = -math.inf
        self.reason = None
        self.hold_until = -math.inf
        self.output = self.create_publisher(Twist, '/cmd_vel_predicted', 1)
        self.crossings = self.create_publisher(PolygonStamped, '/crossing_tracks', 1)
        self.lines = self.create_publisher(Marker, '/obstacle_predictions', 1)
        self.create_subscription(LaserScan, '/scan_nav', self.receive, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_checked_input', self.command, 1)
        self.create_timer(0.025, self.process)
        self.global_connected = None
        self.create_timer(5.0, self.check_global_scan)

    def check_global_scan(self):
        # A visible RViz marker only confirms the tracker. Check the actual
        # costmap endpoint rather than counting RViz or diagnostic subscribers.
        connected = any(
            sub.node_name == 'global_costmap'
            for sub in self.get_subscriptions_info_by_topic(self.global_scan.topic_name)
        )
        if connected == self.global_connected:
            return
        self.global_connected = connected
        if connected:
            self.get_logger().info('global_costmap subscribed to /scan_persistent')
        else:
            self.get_logger().warning('No global_costmap subscription to /scan_persistent')

    def receive(self, scan):
        self.pending.append(scan)

    def process(self):
        now = self.get_clock().now().nanoseconds*1e-9
        while self.pending:
            scan = self.pending[0]
            stamp = Time.from_msg(scan.header.stamp)
            seconds = stamp.nanoseconds*1e-9
            if seconds <= self.last_scan or abs(now-seconds) > 0.45:
                self.pending.popleft()
                continue
            try:
                # 用采样时刻的车体位姿投影这一帧。转弯时若套用最新位姿，墙面也会跟着移动。
                t = self.buffer.lookup_transform('odom', scan.header.frame_id, stamp).transform
            except TransformException:
                return  # Wait for the EKF pose at acquisition time.
            self.pending.popleft()
            break
        else:
            return
        angle = yaw(t.rotation)
        c, s = math.cos(angle), math.sin(angle)
        rotation = np.array([[c, -s], [s, c]])
        origin = np.array([t.translation.x, t.translation.y])
        self.tracks, moving = tracked_beams(scan, origin, rotation, self.tracks, seconds)
        # Only the global planner uses this scan. The original scan was
        # already delivered independently to local avoidance and the guard.
        ranges = np.asarray(scan.ranges)
        indices = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min)
                                 & (ranges <= min(2.5, scan.range_max)))
        angles = scan.angle_min + indices * scan.angle_increment
        endpoints = ranges[indices, None] * np.column_stack((np.cos(angles), np.sin(angles)))
        keep = self.persistence.mask(endpoints @ rotation.T + origin, seconds)
        # 移动箱面的回波可能连续几帧重叠，即使通过了静止筛选，仍要去掉已跟踪的运动点。
        for i in indices[~keep | moving[indices]]:
            scan.ranges[int(i)] = math.nan
        self.global_scan.publish(scan)
        self.last_scan = seconds
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = scan.header.stamp
        marker.type = Marker.LINE_LIST
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.03
        marker.color.r, marker.color.g, marker.color.a = 1.0, 0.5, 1.0
        marker.lifetime.nanosec = 450000000
        crossings = PolygonStamped()
        crossings.header = marker.header
        for track in self.tracks:
            if track.moving() and track.stamp == seconds:
                # Track.observe already requires motion in both halves of a
                # multi-scan window. Deliver its first confirmed velocity promptly.
                # 规划器每次读两个点，取当前位置与 1 s 后位置之差得到速度，z 存点簇半径。
                for position in (track.position, track.position + track.velocity):
                    crossings.polygon.points.append(Point32(
                        x=float(position[0]), y=float(position[1]), z=float(track.radius)))
                # RViz 橙线按 HORIZON 画出预测位移，长度与传给规划器的点对间距不同。
                for pos in (track.position, track.position+HORIZON*track.velocity):
                    marker.points.append(Point(x=float(pos[0]), y=float(pos[1]), z=0.1))
        self.crossings.publish(crossings)
        self.lines.publish(marker)

    def emit(self, cmd, reason, detail=''):
        if reason != self.reason:
            self.get_logger().info(f'prediction={reason} {detail}'.rstrip())
            self.reason = reason
        self.output.publish(cmd)

    def command(self, cmd):
        now = self.get_clock().now().nanoseconds*1e-9
        if not 0 <= now-self.last_scan <= 0.45:
            self.emit(Twist(), 'scan_stale')
            return
        try:
            tf = self.buffer.lookup_transform('odom', 'base_footprint', Time())
        except TransformException:
            self.emit(Twist(), 'tf_unavailable')
            return
        if abs(now-Time.from_msg(tf.header.stamp).nanoseconds*1e-9) > 0.45:
            self.emit(Twist(), 'tf_stale')
            return
        t = tf.transform
        pose = np.array([t.translation.x, t.translation.y, yaw(t.rotation)])
        # 让行检查用当前速度指令推算车的位置，兼顾减速和倒车时的相遇风险。
        conflict = first_conflict(self.tracks, now, pose, cmd.linear.x, cmd.angular.z)
        if conflict is not None:
            # 每次检出冲突都推迟放行时间，避免一帧漏检就让小车重新起步。
            self.hold_until = now+0.25
            x, y = conflict.position
            vx, vy = conflict.velocity
            self.emit(Twist(), 'conflict', f'track_birth={conflict.first_seen:.6f} '
                      f'odom_xy=({x:.2f},{y:.2f}) velocity=({vx:.2f},{vy:.2f})')
        elif now < self.hold_until:
            self.emit(Twist(), 'hold')
        else:
            self.emit(cmd, 'pass')



def main():
    rclpy.init()
    node = PredictiveYield()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
