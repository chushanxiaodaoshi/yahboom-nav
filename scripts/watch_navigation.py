#!/usr/bin/env python3
"""Read-only live summary of the navigation command chain during one drive."""
from pathlib import Path
import time
import math

import numpy as np

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from yahboomcar_nav.relocalize import yaw
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker


TOPICS = ['cmd_vel_nav', 'cmd_vel_localized_input', 'cmd_vel_checked_input', 'cmd_vel_predicted', 'cmd_vel']


def path_errors(points, xy, heading):
    # NavFn samples its path on a fine grid. Use its closest waypoint, then
    # look 25 cm ahead along the polyline to get a stable steering reference.
    distances = np.linalg.norm(points-xy, axis=1)
    nearest = int(np.argmin(distances))
    remainder = points[nearest:]
    lengths = np.cumsum(np.linalg.norm(np.diff(remainder, axis=0), axis=1))
    ahead = min(len(remainder)-1, 1+int(np.searchsorted(lengths, 0.25)))
    dx, dy = remainder[ahead]-xy
    angle = math.atan2(dy, dx)-heading
    bearing = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
    return distances[nearest], bearing if math.hypot(dx, dy) > 0.02 else math.nan


class Watch(Node):
    def __init__(self, stream):
        super().__init__('navigation_observer')
        self.stream = stream
        self.samples = {}
        self.goal = None
        self.path = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(NavPath, '/plan', self.plan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom_raw', self.wheels, qos_profile_sensor_data)
        for topic in TOPICS:
            self.create_subscription(Twist, '/'+topic,
                                     lambda msg, name=topic: self.sample(name, msg),
                                     qos_profile_sensor_data)
        self.create_subscription(Marker, '/obstacle_predictions', self.prediction,
                                 qos_profile_sensor_data)
        self.create_subscription(Log, '/rosout', self.event, qos_profile_sensor_data)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.status, qos_profile_sensor_data)
        self.create_timer(0.2, self.report)

    def sample(self, topic, msg):
        self.samples[topic] = (time.monotonic(), f'{msg.linear.x:.3f}/{msg.angular.z:.3f}')

    def plan(self, msg):
        self.path = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        self.path_frame = msg.header.frame_id
        self.plan_stamp = Time.from_msg(msg.header.stamp).nanoseconds*1e-9

    def wheels(self, msg):
        self.sample('wheels', msg.twist.twist)

    def geometry(self):
        if self.path is None or not len(self.path) or not self.path_frame:
            return 'no_plan'
        try:
            pose = self.tf.lookup_transform(self.path_frame, 'base_footprint', Time())
        except TransformException:
            return 'tf_unavailable'
        now = self.get_clock().now().nanoseconds*1e-9
        age = now-Time.from_msg(pose.header.stamp).nanoseconds*1e-9
        if abs(age) > 0.45:
            return f'tf_age={age:.2f}s'
        t = pose.transform
        xy = np.array([t.translation.x, t.translation.y])
        error, bearing = path_errors(self.path, xy, yaw(t.rotation))
        return (f'xy=({xy[0]:.2f},{xy[1]:.2f}) path_gap={error:.3f}m '
                f'ahead_angle={bearing:.1f}deg plan_age={now-self.plan_stamp:.2f}s')

    def prediction(self, msg):
        self.samples['tracks'] = (time.monotonic(), str(len(msg.points)//2))

    def event(self, msg):
        if msg.name in ('collision_monitor', 'predictive_yield') or (msg.level >= 30 and
                msg.name in ('controller_server', 'bt_navigator', 'planner_server')):
            self.write(f'{msg.name} {msg.msg}')

    def status(self, msg):
        if msg.status_list:
            latest = max(msg.status_list, key=lambda s: (s.goal_info.stamp.sec,
                                                        s.goal_info.stamp.nanosec))
            key = (bytes(latest.goal_info.goal_id.uuid), latest.status)
            if key != self.goal:
                self.write(f'goal {key[0].hex()[:8]} status={latest.status}')
                self.goal = key

    def write(self, line):
        print(time.strftime('%H:%M:%S'), line, file=self.stream, flush=True)

    def report(self):
        now = time.monotonic()
        values = []
        for topic in TOPICS + ['wheels', 'tracks']:
            timestamp, value = self.samples.get(topic, (0, '-'))
            values.append(value if now-timestamp < 0.5 else '-')
        self.write('  '.join(values + [self.geometry()]))


if __name__ == '__main__':
    rclpy.init()
    path = Path.home()/'.ros/log/navigation-watch.log'
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', buffering=1) as stream:
        node = Watch(stream)
        node.write('controller  smoother  localization  prediction  final  wheels  visible_tracks (v/w)')
        print(f'观察中，Ctrl+C 结束观察。{path}', flush=True)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
