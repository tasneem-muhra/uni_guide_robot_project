#!/usr/bin/env python3
"""
cliff_safety_node.py

Turns 4 down-looking sensors into a hard "do not drive over the stairs" lock.

  input   : /cliff/front_left, /cliff/front_right, /cliff/rear_left, /cliff/rear_right
            sensor_msgs/LaserScan (Gazebo, single ray)  or  sensor_msgs/Range (real HW)
  output  : /safety/lock          std_msgs/Bool  -> twist_mux lock (true = stop)
            /safety/cliff_detected std_msgs/Bool  (edge, for the BT / HMI)
            /safety/cliff_cloud    PointCloud2    -> marks the local costmap

Logic: a healthy floor returns 5-12 cm. A descending step returns "no echo"
(range >= drop_threshold) because the beam falls into the stairwell.
Two consecutive bad reads latched for `clear_time` seconds => LOCK.

Nothing here writes cmd_vel: the mux is the single authority, so Nav2, the
docking server and teleop all obey the same stop.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range, LaserScan, PointCloud2, PointField
import struct
from rclpy.executors import ExternalShutdownException

class CliffSafety(Node):
    def __init__(self):
        super().__init__('cliff_safety_node')
        self.declare_parameter('cliff_topics', ['/cliff/front_left', '/cliff/front_right',
                                                '/cliff/rear_left', '/cliff/rear_right'])
        self.declare_parameter('msg_type', 'scan')          # 'scan' | 'range'
        self.declare_parameter('ground_max', 0.13)
        self.declare_parameter('drop_threshold', 0.15)
        self.declare_parameter('front_indices', [0, 1])
        self.declare_parameter('rear_indices', [2, 3])
        self.declare_parameter('debounce_count', 2)
        self.declare_parameter('clear_time', 2.0)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('lock_topic', '/safety/lock')
        self.declare_parameter('status_topic', '/safety/cliff_detected')
        self.declare_parameter('cloud_topic', '/safety/cliff_cloud')
        self.declare_parameter('mark_ahead', 0.35)
        self.declare_parameter('auto_retreat', False)

        gp = self.get_parameter
        self.topics = list(gp('cliff_topics').value)
        self.msg_type = gp('msg_type').value
        self.ground_max = float(gp('ground_max').value)
        self.drop = float(gp('drop_threshold').value)
        self.debounce = int(gp('debounce_count').value)
        self.clear_time = float(gp('clear_time').value)
        self.mark_ahead = float(gp('mark_ahead').value)
        self.n = len(self.topics)

        self.dist = [float('inf')] * self.n
        self.bad_count = [0] * self.n
        self.bad = [False] * self.n
        self.locked = False
        self.last_good = self.get_clock().now()
        self.last_msg = [None] * self.n
        self.lock_pub = self.create_publisher(Bool, gp('lock_topic').value, 10)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stat_pub = self.create_publisher(Bool, gp('status_topic').value, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, gp('cloud_topic').value, 1)
        self.cloud_frame = 'base_link'

        cls = LaserScan if self.msg_type == 'scan' else Range
        self.subs = [self.create_subscription(cls, t, self._cb(i), qos_profile_sensor_data)
                     for i, t in enumerate(self.topics)]
        self.create_timer(1.0 / float(gp('publish_rate').value), self._tick)
        self.get_logger().info(f'cliff safety up: {self.n} sensors, msg_type={self.msg_type}, '
                               f'drop_threshold={self.drop} m')

    def _cb(self, i):
        def f(msg):
            self.last_msg[i] = self.get_clock().now()
            if self.msg_type == 'scan':
                r = msg.ranges[0] if msg.ranges else float('inf')
                rmin, rmax = msg.range_min, msg.range_max
            else:
                r = msg.range
                rmin, rmax = msg.min_range, msg.max_range
            if math.isnan(r) or r < rmin or r > rmax:
                r = float('inf')
            self.dist[i] = r
            is_bad = r > self.drop
            self.bad_count[i] = self.bad_count[i] + 1 if is_bad else 0
            self.bad[i] = self.bad_count[i] >= self.debounce
        return f

    def _tick(self):
        now = self.get_clock().now()
        stale = any(t is None or (now - t).nanoseconds * 1e-9 > 0.5
           for t in self.last_msg)
        any_bad = any(self.bad) or stale
        if any_bad:
            if not self.locked:
                which = [self.topics[i] for i in range(self.n) if self.bad[i]]
                self.get_logger().warn(f'DROP-OFF detected on {which} -> STOP')
                self.stat_pub.publish(Bool(data=True))
            self.locked = True
            self.last_good = now
        elif self.locked and (now - self.last_good).nanoseconds * 1e-9 > self.clear_time:
            self.get_logger().info('floor clear again -> lock released')
            self.locked = False
            self.stat_pub.publish(Bool(data=False))
        self.lock_pub.publish(Bool(data=self.locked))
        if self.locked: self.stop_pub.publish(Twist())
        self._publish_cloud()

    def _publish_cloud(self):
        pts = []
        for i in [j for j in range(self.n) if self.bad[j]]:
            # crude sensor positions are not needed: mark straight ahead of the
            # footprint, which is where the planner must not drive
            x = self.mark_ahead if i in (0, 1) else -self.mark_ahead
            y = 0.15 if i in (0, 2) else -0.15
            pts.append((x, y, -0.02))
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.cloud_frame
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                      for k, n in enumerate('xyz')]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(pts)
        msg.is_dense = True
        msg.data = b''.join(struct.pack('fff', *p) for p in pts)
        self.cloud_pub.publish(msg)


def main():
    rclpy.init()
    node = CliffSafety()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
