#!/usr/bin/env python3
"""Push test for the IMU mount: live roll/pitch/yaw and rates from /imu.

check_imu_frames.py cannot catch a wrong mount (corgi_imu's mount_rpy_deg):
the quaternion and the rate turn the same wrong way and still agree. This
can. Zero it with the robot still, then move it by hand, one axis at a time:

    nose DOWN            pitch +   wy +
    left side DOWN       roll  -   wx -
    turn LEFT (CCW from above)  yaw +   wz +

Angles are relative to the attitude when the script started (Enter re-zeros).
Each row also shows the sign of the largest recent rate, so a quick push is
enough. Ctrl-C to stop.

Usage: imu_push_test.py
"""
import math
import select
import sys

import rclpy
from rclpy.node import Node
from corgi_msgs.msg import ImuStamped


def rpy(w, x, y, z):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [math.degrees(a) for a in (roll, pitch, yaw)]


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class Push(Node):
    def __init__(self):
        super().__init__('imu_push_test')
        self.zero = None
        self.peak = [0.0, 0.0, 0.0]
        self.last = None
        self.create_subscription(ImuStamped, 'imu', self.cb, 10)
        self.create_timer(0.1, self.show)
        print(__doc__.split('Usage')[0])

    def cb(self, m):
        q = m.orientation
        a = rpy(q.w, q.x, q.y, q.z)
        if self.zero is None:
            self.zero = a
        w = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        self.peak = [p * 0.995 if abs(p) > abs(v) else v for p, v in zip(self.peak, w)]
        self.last = [wrap(v - z) for v, z in zip(a, self.zero)]

    def show(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            self.zero = None
            self.peak = [0.0, 0.0, 0.0]
        if self.last is None:
            sys.stdout.write('\rwaiting for /imu ...')
        else:
            r, p, y = self.last
            sys.stdout.write('\rroll %+6.1f  pitch %+6.1f  yaw %+6.1f deg   |  peak rate wx %+5.2f  wy %+5.2f  wz %+5.2f rad/s   '
                             % (r, p, y, *self.peak))
        sys.stdout.flush()


def main():
    rclpy.init()
    n = Push()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    print()


if __name__ == '__main__':
    main()
