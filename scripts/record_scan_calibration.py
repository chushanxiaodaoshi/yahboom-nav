"""Record a supervised lidar calibration run using the navigation motion guard."""
import math
import signal
import sys
import time
from collections import Counter

import rclpy
import rosbag2_py
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformException

from yahboomcar_nav.motion_guard import MotionGuard
from yahboomcar_nav.scan_filter import ScanFilter


SLOW = 0.40
FAST = 1.20
TURN = math.pi / 3
PHASE = '/scan_calibration/phase'
REQUIRED = ('/scan', '/odom', '/odom_raw', '/imu')


class Capture(Node):
    def __init__(self, uri):
        super().__init__('scan_calibration')
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=uri, storage_id='sqlite3'),
                         rosbag2_py.ConverterOptions('cdr', 'cdr'))
        self.counts = Counter()
        self.last = {}
        self.wheel_yaw_rate = 0.0
        self.output_rate = 0.0
        self.command = self.create_publisher(Twist, '/cmd_vel_checked_input', 1)
        self.share_phase = self.create_publisher(String, PHASE, 1)
        self.static = StaticTransformBroadcaster(self)
        laser = TransformStamped()
        laser.header.frame_id = 'base_link'
        laser.child_frame_id = 'laser_frame'
        laser.header.stamp = self.get_clock().now().to_msg()
        laser.transform.translation.x = -0.0046412
        laser.transform.translation.z = 0.094079
        laser.transform.rotation.w = 1.0
        self.static.sendTransform(laser)

        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, cls, ros_type, qos in (
            ('/scan', LaserScan, 'sensor_msgs/msg/LaserScan', qos_profile_sensor_data),
            ('/odom', Odometry, 'nav_msgs/msg/Odometry', qos_profile_sensor_data),
            ('/odom_raw', Odometry, 'nav_msgs/msg/Odometry', qos_profile_sensor_data),
            ('/imu', Imu, 'sensor_msgs/msg/Imu', qos_profile_sensor_data),
            ('/imu/data', Imu, 'sensor_msgs/msg/Imu', qos_profile_sensor_data),
            ('/tf', TFMessage, 'tf2_msgs/msg/TFMessage', qos_profile_sensor_data),
            ('/tf_static', TFMessage, 'tf2_msgs/msg/TFMessage', static_qos),
            ('/cmd_vel', Twist, 'geometry_msgs/msg/Twist', qos_profile_sensor_data),
        ):
            self.register(topic, ros_type)
            self.create_subscription(cls, topic, lambda msg, t=topic: self.record(t, msg), qos)
        self.register(PHASE, 'std_msgs/msg/String')

    def register(self, topic, ros_type):
        self.writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type=ros_type, serialization_format='cdr'))

    def record(self, topic, msg):
        self.writer.write(topic, serialize_message(msg), self.get_clock().now().nanoseconds)
        self.counts[topic] += 1
        self.last[topic] = time.monotonic()
        if topic == '/odom_raw':
            self.wheel_yaw_rate = msg.twist.twist.angular.z
        elif topic == '/cmd_vel':
            self.output_rate = msg.angular.z

    def phase(self, name):
        print(name, flush=True)
        msg = String(data=name)
        self.record(PHASE, msg)
        self.share_phase.publish(msg)

    def send(self, rate):
        msg = Twist()
        msg.angular.z = rate
        self.command.publish(msg)

    def fresh(self):
        now = time.monotonic()
        return all(now - self.last.get(topic, -math.inf) < 0.5 for topic in REQUIRED)


def spin_for(executor, duration):
    end = time.monotonic() + duration
    while (remaining := end - time.monotonic()) > 0:
        executor.spin_once(timeout_sec=remaining)


def wait_seconds(executor, node, duration):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        node.send(0.0)
        spin_for(executor, 0.05)


def guard_ready(node, guard):
    now = guard.get_clock().now().nanoseconds * 1e-9
    if not node.fresh() or not 0 <= now - guard.scan_time <= guard.cfg['source_timeout']:
        return False
    try:
        latest = guard.buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
    except TransformException:
        return False
    stamp = rclpy.time.Time.from_msg(latest.header.stamp).nanoseconds * 1e-9
    return abs(now - stamp) <= guard.cfg['source_timeout']


def await_recovery(executor, node, guard):
    print('传感器或 TF 暂停，已停车，等待恢复', flush=True)
    deadline = time.monotonic() + 3.0
    stable_since = None
    while time.monotonic() < deadline:
        if node.count_publishers('/cmd_vel') != 1:
            raise RuntimeError('/cmd_vel 出现其它发布者')
        node.send(0.0)
        spin_for(executor, 0.05)
        now = time.monotonic()
        if guard_ready(node, guard):
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= 0.5:
                print('数据已恢复，续转剩余角度', flush=True)
                return
        else:
            stable_since = None
    raise RuntimeError('停车后 3 秒内传感器或 TF 未稳定恢复')


def turn(executor, node, guard, label, rate):
    node.phase(label)
    start = last = time.monotonic()
    deadline = start + TURN / abs(rate) + 2.5
    angle = 0.0
    recoveries = 0
    while angle < TURN:
        now = time.monotonic()
        if node.count_publishers('/cmd_vel') != 1:
            raise RuntimeError('/cmd_vel 出现其它发布者')
        if guard.reason == 'rotate_stop':
            raise RuntimeError('转向被近场停车保护中止')
        blocked = guard.reason in ('scan_stale', 'tf_unavailable', 'tf_stale')
        if not node.fresh() or blocked:
            node.send(0.0)
            if recoveries >= 2:
                raise RuntimeError('本段已两次暂停，传感器或 TF 再次中断')
            recoveries += 1
            await_recovery(executor, node, guard)
            # 恢复后从当前时刻继续积分，停车等待的时间不计入转角。
            last = start = time.monotonic()
            deadline += last - now
            continue
        if now > deadline:
            raise RuntimeError(f'在规定时间内未完成转向，轮速累计 {math.degrees(angle):.1f}°')
        if now - start > 0.4 and (guard.reason != 'clear'
                                  or node.output_rate * rate <= 0):
            raise RuntimeError(f'转向被停车保护中止 ({guard.reason})')
        if not math.isfinite(node.wheel_yaw_rate):
            raise RuntimeError('轮式里程计角速度无效')
        # 用原始轮速判断转过的角度，避免待验证的融合里程计异常时整段采样卡住。
        angle += math.copysign(1.0, rate) * node.wheel_yaw_rate * (now - last)
        last = now
        node.send(rate)
        spin_for(executor, 0.05)
    node.send(0.0)
    node.phase('pause')
    wait_seconds(executor, node, 2.0)


def run(uri):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    node = Capture(uri)
    scan_filter = ScanFilter()
    guard = MotionGuard()
    for item in (node, scan_filter, guard):
        executor.add_node(item)
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if (node.fresh() and node.count_publishers('/cmd_vel') == 1
                    and guard.output.get_subscription_count() >= 2
                    and node.counts['/tf_static']
                    and math.isfinite(guard.scan_time)):
                break
        else:
            raise RuntimeError('等待实车雷达、IMU、里程计、TF 或速度订阅端超时')
        node.phase('static_start')
        wait_seconds(executor, node, 3.0)
        for label, rate in (('left_slow', SLOW), ('right_slow', -SLOW),
                            ('left_fast', FAST), ('right_fast', -FAST)):
            turn(executor, node, guard, label, rate)
        node.phase('static_end')
        wait_seconds(executor, node, 2.0)
        node.phase('complete')
        print(dict(node.counts), flush=True)
    except (RuntimeError, KeyboardInterrupt) as exc:
        node.phase('aborted')
        print(f'标定中止 {exc}', file=sys.stderr)
        return 1
    finally:
        # Publish zero through the same guarded output even if queued work or
        # bag writes prevented the executor from processing a final request.
        for _ in range(12):
            guard.output.publish(Twist())
            time.sleep(0.05)
        for item in (guard, scan_filter, node):
            executor.remove_node(item)
            item.destroy_node()
        executor.shutdown()
        del node.writer
        rclpy.shutdown()


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


if __name__ == '__main__':
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    sys.exit(run(sys.argv[1]))
