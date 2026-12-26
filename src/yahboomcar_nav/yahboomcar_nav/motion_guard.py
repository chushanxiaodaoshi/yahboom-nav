"""Final navigation velocity gate using direction-specific lidar regions."""
from collections import deque
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .relocalize import yaw


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def region_scale(points, v, w, config):
    if v and w:
        return 0., 'mixed_command'
    x, y = points.T
    half_length, half_width = 0.15, 0.10
    # 原地转向时检查车身四周的矩形区域，平移时只沿行驶方向延长检测区。
    if w:
        margin = config['rotation_margin']
        inside = (abs(x) <= half_length+margin) & (abs(y) <= half_width+margin)
        return (0., 'rotate_stop') if inside.sum() >= config['trigger_points'] else (1., 'clear')
    # 倒车时将纵轴反向，车尾就能复用车头的停车区和减速区。两区重叠时停车优先。
    along = x if v > 0 else -x
    for zone, scale in [('stop', 0.), ('slow', config['slowdown_ratio'])]:
        inside = ((along >= -half_length) & (along <= half_length+config[zone+'_end_margin'])
                  & (abs(y) <= half_width+config[zone+'_side_margin']))
        if inside.sum() >= config['trigger_points']:
            return scale, zone
    return 1., 'clear'


class MotionGuard(Node):
    def __init__(self):
        super().__init__('motion_guard')
        defaults = {'cmd_vel_in_topic': 'cmd_vel_checked_input', 'source_timeout': 0.5,
                    'command_timeout': 0.30, 'trigger_points': 5, 'rotation_margin': 0.01,
                    'stop_end_margin': 0.05, 'stop_side_margin': 0.01,
                    'slow_end_margin': 0.10, 'slow_side_margin': 0.03, 'slowdown_ratio': 0.4}
        self.cfg = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending = deque(maxlen=12)
        self.points = np.empty((0, 2))
        self.scan_time = self.cmd_time = -math.inf
        self.cmd = Twist()
        self.reason = None
        self.output = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(LaserScan, '/scan_nav', self.pending.append, qos_profile_sensor_data)
        self.create_subscription(Twist, self.cfg['cmd_vel_in_topic'], self.command, 1)
        self.create_timer(0.05, self.publish)

    def command(self, msg):
        self.cmd = msg
        self.cmd_time = time.monotonic()
        self.publish()

    def update_scan(self, now):
        # Transform the newest resolvable scan to odom at acquisition time.
        for i in range(len(self.pending)-1, -1, -1):
            scan = self.pending[i]
            stamp = Time.from_msg(scan.header.stamp)
            seconds = stamp.nanoseconds*1e-9
            if not 0 <= now-seconds <= self.cfg['source_timeout'] or seconds <= self.scan_time:
                continue
            try:
                t = self.buffer.lookup_transform('odom', scan.header.frame_id, stamp).transform
            except TransformException:
                continue
            for _ in range(i+1):
                self.pending.popleft()
            r = np.asarray(scan.ranges)
            idx = np.flatnonzero(np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max))
            # 正无穷表示量程内无回波。若既无有效距离也无正无穷，就不能据此判定前方畅通。
            if not len(idx) and not np.isposinf(r).any():
                self.scan_time = -math.inf
                return
            angles = scan.angle_min + idx*scan.angle_increment
            points = r[idx, None]*np.column_stack((np.cos(angles), np.sin(angles)))
            self.points = points @ rotation(yaw(t.rotation)).T + [t.translation.x, t.translation.y]
            self.scan_time = seconds
            return

    def evaluate(self, now):
        v, w = self.cmd.linear.x, self.cmd.angular.z
        # 速度指令按本机接收时间判超时，扫描和 TF 则用 ROS 时钟对照消息时间戳。
        if time.monotonic()-self.cmd_time > self.cfg['command_timeout'] or not (v or w):
            return 0., 'idle'
        if not math.isfinite(v) or not math.isfinite(w) or (v and w):
            return 0., 'invalid_command'
        if not 0 <= now-self.scan_time <= self.cfg['source_timeout']:
            return 0., 'scan_stale'
        try:
            tf = self.buffer.lookup_transform('odom', 'base_footprint', Time())
        except TransformException:
            return 0., 'tf_unavailable'
        if abs(now-Time.from_msg(tf.header.stamp).nanoseconds*1e-9) > self.cfg['source_timeout']:
            return 0., 'tf_stale'
        t = tf.transform
        # 把采样时存入 odom 的点转回当前车体坐标系，计入从扫描到下发指令之间的车身运动。
        points = (self.points-[t.translation.x, t.translation.y]) @ rotation(yaw(t.rotation))
        return region_scale(points, v, w, self.cfg)

    def publish(self):
        now = self.get_clock().now().nanoseconds*1e-9
        self.update_scan(now)
        scale, reason = self.evaluate(now)
        cmd = Twist()
        if scale:
            cmd.linear.x = self.cmd.linear.x * scale
            cmd.angular.z = self.cmd.angular.z * scale
        self.output.publish(cmd)
        if reason != self.reason:
            self.get_logger().info(f'guard={reason}')
            self.reason = reason


def main():
    rclpy.init()
    node = MotionGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
