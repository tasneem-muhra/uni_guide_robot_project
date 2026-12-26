#!/usr/bin/env python3
import math
import os
import re
import threading
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


KEYWORDS_MAP = {
    "embedded_systems_lab": [
        "embedded_systems_lab", "embedded systems lab", "embedded systems", "embedded"
    ],
    "ai_lab": [
        "ai_lab", "ai lab", "artificial intelligence lab", "artificial intelligence", "ai"
    ],
    "neural_networks_lab": [
        "neural_networks_lab", "neural networks lab", "neural networks", "neural net", "neural"
    ],
    "networks_lab": [
        "networks_lab", "networks lab", "network lab", "networking lab", "networks", "network"
    ],
    "reading_room": [
        "reading_room", "reading room", "reading"
    ],
    "lecture_hall_10": [
        "lecture_hall_10", "lecture hall 10", "hall 10", "lecture 10"
    ],
}


# Point in the corridor just in front of each door (map frame): (x, y, yaw)
DOOR_POINTS = {
    "embedded_systems_lab": (0.5, 0.45, math.pi / 2),
    "ai_lab": (0.5, -0.45, -math.pi / 2),
    "neural_networks_lab": (4.5, 0.45, math.pi / 2),
    "networks_lab": (4.5, -0.45, -math.pi / 2),
    "reading_room": (8.5, 0.45, math.pi / 2),
    "lecture_hall_10": (8.5, -0.45, -math.pi / 2),
    "stair_room": (9.95, 0.0, 0.0),
}
LOW_BATTERY = 0.20  # go to the charger below this level
CHARGED = 0.80  # accept destinations again above this level
DOOR_CLOSED_RANGE = 0.8  # metres, measured from the lidar


def resolve_locations_path(custom_path: str | None = None) -> Path:
    if custom_path:
        return Path(os.path.expanduser(custom_path)).resolve()

    script_relative = Path(__file__).resolve().parent / "config" / "locations.yaml"
    if script_relative.is_file():
        return script_relative

    return Path("/ws/src/guide_robot/config/locations.yaml")


def yaw_to_quaternion(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def normalize_text(text: str) -> str:
    text = text.lower().replace("_", " ")
    text = re.sub(r"[^\w\s]", " ", text)
    return re.sub(r"\s+", " ", text).strip()


class GuideCommandNode(Node):
    def __init__(self, locations_path: str | None = None, return_wait_sec: float = 5.0):
        super().__init__("guide_command_node")
        self.return_wait_sec = return_wait_sec
        self.busy_lock = threading.Lock()
        self.is_busy = False
        self.cancel_event = threading.Event()

        resolved_path = resolve_locations_path(locations_path)
        self.get_logger().info(f"Loading locations from: {resolved_path}")

        data = {}
        if resolved_path.is_file():
            with open(resolved_path, "r", encoding="utf-8") as f:
                loaded = yaml.safe_load(f)
                if isinstance(loaded, dict):
                    data = loaded
        else:
            self.get_logger().warn(f"locations.yaml not found at {resolved_path}. Using defaults.")

        self.locations = data.get("locations") or {}
        home_cfg = data.get("home") or {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self.home_pose = self._build_pose(
            float(home_cfg.get("x", 0.0)),
            float(home_cfg.get("y", 0.0)),
            float(home_cfg.get("yaw", 0.0)),
        )

        self.create_subscription(
            PoseWithCovarianceStamped,
            "/initialpose",
            self._on_initial_pose,
            10,
        )

        # "charger" in locations.yaml; home if it is not there
        charger = data.get("charger") or home_cfg
        self.charger = (float(charger.get("x", 0.0)), float(charger.get("y", 0.0)),
                        float(charger.get("yaw", 0.0)))
        self.battery = None
        self.charge_mode = False
        self.charge_pub = self.create_publisher(Bool, "/battery/charging", 10)
        self.create_subscription(BatteryState, "/battery_state", self._on_battery, 10)

        self.last_scan = None
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

        self.navigator = BasicNavigator(node_name="guide_basic_navigator")
        self.get_logger().info("Waiting for Nav2 to become active...")
        self.navigator.waitUntilNav2Active()
        self.get_logger().info("Nav2 is active! Home pose is ready.")

    def _build_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0

        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def _on_initial_pose(self, msg: PoseWithCovarianceStamped):
        self.home_pose = PoseStamped()
        self.home_pose.header.frame_id = "map"
        self.home_pose.header.stamp = self.get_clock().now().to_msg()
        self.home_pose.pose = msg.pose.pose
        self.get_logger().info(
            f"Updated home pose from /initialpose -> "
            f"(x={self.home_pose.pose.position.x:.2f}, y={self.home_pose.pose.position.y:.2f})"
        )

    def _on_battery(self, msg: BatteryState):
        self.battery = msg.percentage
        if msg.percentage < LOW_BATTERY and not self.charge_mode:
            print(f"\n>>> Uni student, my battery is low ({msg.percentage:.0%}). "
                  "I am stopping and going to the charger. <<<\n")
            self._start_charging_trip()

    def _start_charging_trip(self):
        with self.busy_lock:
            self.charge_mode = True
            if self.is_busy:
                self.cancel_event.set()  # stop the current task first
        threading.Thread(target=self._go_and_charge, daemon=True).start()

    def _go_and_charge(self):
        while True:  # wait for the previous task to end
            with self.busy_lock:
                if not self.is_busy:
                    self.is_busy = True
                    self.cancel_event.clear()
                    break
            time.sleep(0.2)
        try:
            while True:
                result = self._send_and_wait("charger", self._build_pose(*self.charger))
                if self.cancel_event.is_set():
                    print("Stopped. Type 'charge' to send me to the charger again.")
                    return
                if result == TaskResult.SUCCEEDED:
                    break
                print("\n>>> I can't reach the charger. Please clear the way or open the door. <<<\n")
                if self.cancel_event.wait(10.0):
                    return
            print("Charging...")
            self.charge_pub.publish(Bool(data=True))
            while self.battery is None or self.battery < CHARGED:
                if self.cancel_event.wait(1.0):
                    return
            self.charge_mode = False
            print(f"\n>>> Battery is {self.battery:.0%}. I am ready for a new destination. <<<\n")
        finally:
            self.charge_pub.publish(Bool(data=False))
            with self.busy_lock:
                self.is_busy = False

    def _on_scan(self, msg: LaserScan):
        self.last_scan = msg

    def _door_is_closed(self):
        """Look straight ahead (+-15 deg). Returns True, False, or None (no data)."""
        self.last_scan = None
        time.sleep(1.5)  # wait for a fresh scan taken while standing still
        scan = self.last_scan
        if scan is None:
            return None
        front = sorted(
            r for i, r in enumerate(scan.ranges)
            if abs(scan.angle_min + i * scan.angle_increment) < math.radians(15)
            and r > 0.0  # drops NaN and -inf, keeps +inf (nothing ahead)
        )
        if not front:
            return None
        median = front[len(front) // 2]
        self.get_logger().info(f"Distance ahead at the door: {median:.2f} m")
        return median < DOOR_CLOSED_RANGE

    def _return_home(self):
        self.get_logger().info(f"Waiting {self.return_wait_sec:.1f}s before returning home...")
        if self.cancel_event.wait(self.return_wait_sec):
            return
        home_goal = PoseStamped()
        home_goal.header.frame_id = "map"
        home_goal.pose = self.home_pose.pose
        for attempt in range(1, 7):
            result = self._send_and_wait("home", home_goal)
            if self.cancel_event.is_set():
                return
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info("Returned safely to home position.")
                return
            print("\n>>> I can't get out, the way is blocked. "
                  f"Please open the door. (attempt {attempt}/6) <<<\n")
            if self.cancel_event.wait(10.0):
                return
        print("\n>>> I am still blocked. Please call a staff member. <<<\n")

    def match_location(self, raw_text: str):
        norm = normalize_text(raw_text)

        if norm in ("home", "start", "base", "return", "go home", "go back"):
            return "home", None

        for place_key, phrases in KEYWORDS_MAP.items():
            if place_key not in self.locations:
                continue
            for phrase in phrases:
                norm_phrase = normalize_text(phrase)
                if norm_phrase and f" {norm_phrase} " in f" {norm} ":
                    return place_key, self.locations[place_key]

        for place_key, coords in self.locations.items():
            norm_key = normalize_text(place_key)
            if norm_key and f" {norm_key} " in f" {norm} ":
                return place_key, coords

        return None, None

    def _send_and_wait(self, label: str, target_pose: PoseStamped) -> TaskResult:
        target_pose.header.stamp = self.get_clock().now().to_msg()
        self.get_logger().info(
            f"Navigating to {label} -> "
            f"(x={target_pose.pose.position.x:.2f}, y={target_pose.pose.position.y:.2f})"
        )
        if self.cancel_event.is_set():
            return TaskResult.CANCELED
        self.navigator.goToPose(target_pose)

        cancel_sent = False
        while not self.navigator.isTaskComplete():
            # cancel from this thread only: the navigator must not be spun by two threads
            if self.cancel_event.is_set() and not cancel_sent:
                self.navigator.cancelTask()
                cancel_sent = True
            time.sleep(0.2)

        if self.cancel_event.is_set():
            return TaskResult.CANCELED

        return self.navigator.getResult()

    def _navigate_and_return(self, place_key: str, target_pose: PoseStamped, auto_return: bool):
        try:
            name = place_key.replace("_", " ")
            if place_key in DOOR_POINTS:
                door = self._build_pose(*DOOR_POINTS[place_key])
                result = self._send_and_wait(f"{place_key} door", door)
                if self.cancel_event.is_set():
                    return
                if result != TaskResult.SUCCEEDED:
                    self.get_logger().warn(f"Could not reach the door of {name} (status: {result}).")
                    return
                closed = self._door_is_closed()
                if self.cancel_event.is_set():
                    return
                if closed is None:
                    self.get_logger().warn("No lidar data, cannot check the door. Stopping here.")
                    return
                if closed:
                    print(f"\n>>> Uni student, the {name} is here, "
                          "but I can't go inside because the door is closed. <<<\n")
                    if auto_return:
                        self._return_home()
                    return

            result = self._send_and_wait(place_key, target_pose)
            if self.cancel_event.is_set():
                return
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info(f"Arrived at {place_key}.")
                if auto_return:
                    self._return_home()
            else:
                self.get_logger().warn(f"Navigation to {place_key} did not succeed (status: {result}).")
        except Exception as exc:
            self.get_logger().error(f"Error during navigation task: {exc}")
        finally:
            with self.busy_lock:
                self.is_busy = False

    def handle_text_command(self, user_text: str):
        cmd = user_text.strip()
        if not cmd:
            return

        if normalize_text(cmd) in ("stop", "cancel"):
            with self.busy_lock:
                if self.is_busy:
                    self.cancel_event.set()
                    print("Stopping. Type a new destination when you are ready.")
                else:
                    print("The robot has no active task.")
            return

        if self.charge_mode:
            if normalize_text(cmd) == "charge" and not self.is_busy:
                self._start_charging_trip()
            else:
                print("My battery is low. I can't take destinations until I am charged.")
            return

        with self.busy_lock:
            if self.is_busy:
                print("Robot is currently busy with a task. Please wait.")
                return

            place_key, coords = self.match_location(cmd)
            if place_key == "home":
                self.cancel_event.clear()
                self.is_busy = True
                threading.Thread(
                    target=self._navigate_and_return,
                    args=("home", self.home_pose, False),
                    daemon=True,
                ).start()
                return

            if not coords:
                print(f'Unknown destination in command: "{cmd}"')
                print(
                    f"Available destinations: {', '.join(self.locations)}, home"
                )
                return

            goal = self._build_pose(
                float(coords["x"]),
                float(coords["y"]),
                float(coords.get("yaw", 0.0)),
            )
            self.cancel_event.clear()
            self.is_busy = True
            threading.Thread(
                target=self._navigate_and_return,
                args=(place_key, goal, True),
                daemon=True,
            ).start()


def input_loop(node: GuideCommandNode, executor: SingleThreadedExecutor):
    print("\n=== Ready! Enter destination name and press Enter (or type 'q' to quit) ===")
    while rclpy.ok():
        try:
            text = input("Destination > ").strip()
        except (EOFError, KeyboardInterrupt):
            break

        if text.lower() in ("q", "quit", "exit"):
            executor.shutdown()
            rclpy.shutdown()
            break

        node.handle_text_command(text)


def main():
    rclpy.init()
    node = GuideCommandNode(return_wait_sec=5.0)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        input_loop(node, executor)
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
