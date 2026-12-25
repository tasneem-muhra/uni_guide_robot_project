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

    def match_location(self, raw_text: str):
        norm = normalize_text(raw_text)

        if norm in ("home", "start", "base", "return", "go home", "go back"):
            return "home", None

        for place_key, phrases in KEYWORDS_MAP.items():
            if place_key not in self.locations:
                continue
            for phrase in phrases:
                norm_phrase = normalize_text(phrase)
                if norm_phrase and norm_phrase in norm:
                    return place_key, self.locations[place_key]

        for place_key, coords in self.locations.items():
            norm_key = normalize_text(place_key)
            if norm_key and norm_key in norm:
                return place_key, coords

        return None, None

    def _send_and_wait(self, label: str, target_pose: PoseStamped) -> TaskResult:
        target_pose.header.stamp = self.get_clock().now().to_msg()
        self.get_logger().info(
            f"Navigating to {label} -> "
            f"(x={target_pose.pose.position.x:.2f}, y={target_pose.pose.position.y:.2f})"
        )
        self.navigator.goToPose(target_pose)

        while not self.navigator.isTaskComplete():
            time.sleep(0.2)

        return self.navigator.getResult()

    def _navigate_and_return(self, place_key: str, target_pose: PoseStamped, auto_return: bool):
        try:
            result = self._send_and_wait(place_key, target_pose)
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info(f"Arrived at {place_key}.")
                if auto_return:
                    self.get_logger().info(
                        f"Waiting {self.return_wait_sec:.1f}s before returning home..."
                    )
                    time.sleep(self.return_wait_sec)

                    home_goal = PoseStamped()
                    home_goal.header.frame_id = "map"
                    home_goal.header.stamp = self.get_clock().now().to_msg()
                    home_goal.pose = self.home_pose.pose

                    home_res = self._send_and_wait("home", home_goal)
                    if home_res == TaskResult.SUCCEEDED:
                        self.get_logger().info("Returned safely to home position.")
                    else:
                        self.get_logger().warn(f"Return task finished with status: {home_res}")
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

        with self.busy_lock:
            if self.is_busy:
                print("Robot is currently busy with a task. Please wait.")
                return

            place_key, coords = self.match_location(cmd)
            if place_key == "home":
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
                    "Available destinations: embedded_systems_lab, ai_lab, "
                    "neural_networks_lab, networks_lab, reading_room, lecture_hall_10, home"
                )
                return

            goal = self._build_pose(
                float(coords["x"]),
                float(coords["y"]),
                float(coords.get("yaw", 0.0)),
            )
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
