#!/usr/bin/env python3

import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class HoldToDrive(Node):
    def __init__(self):
        super().__init__('hold_to_drive')
        self.declare_parameter('linear_speed', 0.10)
        self.declare_parameter('angular_speed', 0.60)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('release_debounce_ms', 80)

        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        publish_rate = float(self.get_parameter('publish_rate').value)
        self.release_debounce_ms = int(
            self.get_parameter('release_debounce_ms').value
        )
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.active_key = None
        self.release_job = None

        self.root = tk.Tk()
        self.root.title('Yahboom Hold-to-Drive')
        self.root.geometry('500x300')
        self.root.resizable(False, False)

        tk.Label(
            self.root,
            text='按住移动，松开即停',
            font=('Sans', 20, 'bold'),
        ).pack(pady=(24, 12))
        tk.Label(
            self.root,
            text=(
                'W / ↑：前进        S / ↓：后退\n'
                'A / ←：左转        D / →：右转\n\n'
                'K 或空格：立即停车\n'
                '窗口失焦或关闭时也会自动停车'
            ),
            font=('Sans', 14),
            justify='center',
        ).pack(pady=8)

        self.status = tk.Label(
            self.root,
            text='已停车',
            fg='red',
            font=('Sans', 16, 'bold'),
        )
        self.status.pack(pady=12)

        self.root.bind('<KeyPress>', self.on_key_press)
        self.root.bind('<KeyRelease>', self.on_key_release)
        self.root.bind('<FocusOut>', self.on_focus_out)
        self.root.protocol('WM_DELETE_WINDOW', self.on_close)

        interval_ms = max(20, int(1000.0 / publish_rate))
        self.root.after(interval_ms, self.publish_loop, interval_ms)
        self.root.after(100, self.spin_ros)
        self.root.after(200, self.root.focus_force)

    @staticmethod
    def normalize_key(event):
        key = event.keysym.lower()
        aliases = {'up': 'w', 'down': 's', 'left': 'a', 'right': 'd'}
        return aliases.get(key, key)

    def command_for_key(self, key):
        command = Twist()
        labels = {'w': '前进', 's': '后退', 'a': '左转', 'd': '右转'}
        if key == 'w':
            command.linear.x = self.linear_speed
        elif key == 's':
            command.linear.x = -self.linear_speed
        elif key == 'a':
            command.angular.z = self.angular_speed
        elif key == 'd':
            command.angular.z = -self.angular_speed
        else:
            return None, None
        return command, labels[key]

    def on_key_press(self, event):
        key = self.normalize_key(event)
        if key in ('k', 'space'):
            self.stop()
            return
        command, label = self.command_for_key(key)
        if command is None:
            return
        if self.release_job is not None:
            self.root.after_cancel(self.release_job)
            self.release_job = None
        self.active_key = key
        self.publisher.publish(command)
        self.status.configure(text=label, fg='green')

    def on_key_release(self, event):
        key = self.normalize_key(event)
        if key != self.active_key:
            return
        if self.release_job is not None:
            self.root.after_cancel(self.release_job)
        # 键盘连发可能插入短暂的松键事件。若同一按键很快再次按下，上面的回调会取消停车。
        self.release_job = self.root.after(
            self.release_debounce_ms,
            lambda: self.finish_release(key),
        )

    def finish_release(self, key):
        self.release_job = None
        if key == self.active_key:
            self.stop()

    def on_focus_out(self, _event):
        self.stop()

    def publish_loop(self, interval_ms):
        if self.active_key is not None:
            command, _ = self.command_for_key(self.active_key)
            if command is not None:
                self.publisher.publish(command)
        self.root.after(interval_ms, self.publish_loop, interval_ms)

    def spin_ros(self):
        if rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            self.root.after(20, self.spin_ros)

    def stop(self):
        if self.release_job is not None:
            self.root.after_cancel(self.release_job)
            self.release_job = None
        self.active_key = None
        self.publisher.publish(Twist())
        self.status.configure(text='已停车', fg='red')

    def on_close(self):
        self.stop()
        self.publisher.publish(Twist())
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = HoldToDrive()
    try:
        node.run()
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
