#!/usr/bin/env python3
"""Simple continuous keyboard teleop for the Airy robot.

Keys:
    i / , : forward / backward
    j / l : turn left / right
    k     : stop
    Ctrl-C: quit

The last command is republished on /cmd_vel at 20 Hz so a single key press
keeps driving (the chassis watchdog stops the wheels after 0.5 s without a
new command).
"""

import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist


# key -> (linear.x, angular.z) direction
KEYS = {
    'i': (1.0, 0.0),
    ',': (-1.0, 0.0),
    'j': (0.0, 1.0),
    'l': (0.0, -1.0),
    'k': (0.0, 0.0),
}


def main():
    rclpy.init()
    node = rclpy.create_node('airy_teleop')
    speed = 0.2      # m/s
    turn = 0.5       # rad/s
    period = 0.05    # 20 Hz
    pub = node.create_publisher(Twist, 'cmd_vel', 10)

    stop = False

    def on_signal(signum, frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    is_tty = sys.stdin.isatty()
    old_settings = termios.tcgetattr(sys.stdin.fileno()) if is_tty else None
    if is_tty:
        tty.setraw(sys.stdin.fileno())

    vx = wz = 0.0
    msg = Twist()

    def publish_zero():
        zero = Twist()
        for _ in range(5):
            pub.publish(zero)
            time.sleep(0.01)

    try:
        print('键盘控制: i 前进  , 后退  j 左转  l 右转  k 停止  Ctrl-C 退出')
        while not stop:
            if is_tty:
                ready, _, _ = select.select([sys.stdin], [], [], period)
                if ready:
                    key = sys.stdin.read(1)
                    if key == '\x03':
                        stop = True
                    elif key in KEYS:
                        vx, wz = KEYS[key]
                        print('前进' if vx > 0 else '后退' if vx < 0
                              else '左转' if wz > 0 else '右转' if wz < 0
                              else '停止')
            else:
                time.sleep(period)

            msg.linear.x = vx * speed
            msg.angular.z = wz * turn
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
    except Exception as exc:
        print(f'teleop error: {exc}')
    finally:
        publish_zero()
        if old_settings is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN,
                              old_settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
