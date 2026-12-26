#!/usr/bin/env python3
"""Simulated battery: drains slowly, charges while /battery/charging is true."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32


class BatterySim(Node):
    def __init__(self):
        super().__init__("battery_sim")
        self.level = 100.0
        self.charging = False
        self.pub = self.create_publisher(BatteryState, "/battery_state", 10)
        self.create_subscription(Float32, "/battery/set", self.on_set, 10)
        self.create_subscription(Bool, "/battery/charging", self.on_charging, 10)
        self.create_timer(1.0, self.tick)

    def on_set(self, msg):
        self.level = min(100.0, max(0.0, msg.data))

    def on_charging(self, msg):
        self.charging = msg.data

    def tick(self):
        step = 1.0 if self.charging else -0.1
        self.level = min(100.0, max(0.0, self.level + step))
        msg = BatteryState()
        msg.percentage = self.level / 100.0
        msg.present = True
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(BatterySim())


if __name__ == "__main__":
    main()
