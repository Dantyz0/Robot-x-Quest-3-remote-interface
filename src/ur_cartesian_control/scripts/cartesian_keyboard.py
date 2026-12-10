#!/usr/bin/env python3
"""Keyboard teleop for the Cartesian pose controller.

Q/W step X, A/S step Y, and Z/X step Z in the command frame. The left key of
each pair decreases that coordinate and the right key increases it.
"""

import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

KEY_STEPS = {
    "q": ("x", -1.0),
    "w": ("x", 1.0),
    "a": ("y", -1.0),
    "s": ("y", 1.0),
    "z": ("z", -1.0),
    "x": ("z", 1.0),
}


def apply_key(pose, key, step):
    """Add one keyboard step to a pose. Returns False for an unknown key."""
    binding = KEY_STEPS.get(key.lower())
    if binding is None or step == 0.0:
        return False
    axis, sign = binding
    current = getattr(pose.position, axis)
    setattr(pose.position, axis, current + sign * step)
    return True


class CartesianKeyboard(Node):
    def __init__(self):
        super().__init__("cartesian_keyboard")
        self.step = self.declare_parameter("step_m", 0.01).value
        current_topic = self.declare_parameter(
            "current_pose_topic", "/pose_controller/current_pose").value
        target_topic = self.declare_parameter(
            "target_topic", "/pose_controller/target_frame").value
        self.current = None
        self.target = None
        self.create_subscription(PoseStamped, current_topic, self.on_current, 10)
        self.publisher = self.create_publisher(PoseStamped, target_topic, 10)
        self.get_logger().info(
            "Keyboard teleop ready. Q/W = X, A/S = Y, Z/X = Z, step %.0f mm. "
            "R resets to the current pose." % (self.step * 1000.0))

    def on_current(self, msg):
        self.current = msg
        if self.target is None and finite_pose(msg.pose):
            self.target = PoseStamped()
            self.target.header.frame_id = msg.header.frame_id or "base"
            copy_pose(self.target.pose, msg.pose)

    def handle_key(self, key):
        if key.lower() == "r":
            if self.current is None:
                return False
            self.target = PoseStamped()
            self.target.header.frame_id = self.current.header.frame_id or "base"
            copy_pose(self.target.pose, self.current.pose)
            self.publish_target()
            return True
        if self.target is None:
            return False
        if not apply_key(self.target.pose, key, self.step):
            return False
        self.publish_target()
        return True

    def publish_target(self):
        self.target.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.target)
        position = self.target.pose.position
        print(
            "\rtarget %s  x %7.3f  y %7.3f  z %7.3f" % (
                self.target.header.frame_id, position.x, position.y, position.z),
            end="",
            flush=True)


def copy_pose(dst, src):
    dst.position.x = src.position.x
    dst.position.y = src.position.y
    dst.position.z = src.position.z
    dst.orientation.x = src.orientation.x
    dst.orientation.y = src.orientation.y
    dst.orientation.z = src.orientation.z
    dst.orientation.w = src.orientation.w


def finite_pose(pose):
    values = (
        pose.position.x, pose.position.y, pose.position.z,
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
    return all(value == value and abs(value) != float("inf") for value in values)


def print_help():
    print(
        "Cartesian keyboard teleop\n"
        "  Q/W : -X / +X\n"
        "  A/S : -Y / +Y\n"
        "  Z/X : -Z / +Z\n"
        "  R   : reset the target to the current tool pose\n"
        "  Ctrl-C to quit\n")


def main():
    if not sys.stdin.isatty():
        print("cartesian_keyboard needs a real terminal. Run it with ros2 run.", file=sys.stderr)
        return 1
    stdin = sys.stdin.fileno()
    settings = termios.tcgetattr(stdin)
    rclpy.init()
    node = CartesianKeyboard()
    print_help()
    try:
        tty.setcbreak(stdin)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            readable, _, _ = select.select([stdin], [], [], 0.05)
            if not readable:
                continue
            for key in os.read(stdin, 8).decode("utf-8", errors="ignore"):
                if key == "\x03":
                    return 0
                node.handle_key(key)
    finally:
        print()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
