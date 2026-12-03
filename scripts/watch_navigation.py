#!/usr/bin/env python3
"""Read-only live summary of the navigation command chain during one drive."""
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker


TOPICS = ['cmd_vel_localized_input', 'cmd_vel_checked_input', 'cmd_vel_predicted', 'cmd_vel']


class Watch(Node):
    def __init__(self, stream):
        super().__init__('navigation_observer')
        self.stream = stream
        self.samples = {}
        self.goal = None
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
        for topic in TOPICS + ['tracks']:
            timestamp, value = self.samples.get(topic, (0, '-'))
            values.append(value if now-timestamp < 0.5 else '-')
        self.write('  '.join(values))


if __name__ == '__main__':
    rclpy.init()
    path = Path.home()/'.ros/log/navigation-watch.log'
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', buffering=1) as stream:
        node = Watch(stream)
        node.write('smoother  localization  prediction  final  visible_tracks (v/w)')
        print(f'观察中，Ctrl+C 结束观察。{path}', flush=True)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
