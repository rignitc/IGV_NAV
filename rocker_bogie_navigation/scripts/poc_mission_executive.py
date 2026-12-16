#!/usr/bin/env python3
"""Interactive 5-Task ROBOFEST PoC Mission Executive (controlled via /poc/task_cmd)."""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PocMissionExecutive(Node):
    def __init__(self):
        super().__init__("poc_mission_executive")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("use_gt_pose", False)
        self.declare_parameter("nominal_speed", 0.45)
        self.declare_parameter("turn_speed", 0.75)
        self.declare_parameter("stop_hold_sec", 4.0)
        self.declare_parameter("auto_start", False)

        odom_topic = str(self.get_parameter("odom_topic").value)
        use_gt_pose = bool(self.get_parameter("use_gt_pose").value)
        self._v_nom = float(self.get_parameter("nominal_speed").value)
        self._w_turn = float(self.get_parameter("turn_speed").value)
        self._stop_hold_sec = float(self.get_parameter("stop_hold_sec").value)
        self._auto_start = bool(self.get_parameter("auto_start").value)

        self._pose = None  # (x, y, yaw)
        self._stop_triggered = False
        self._park_pose = None
        self._pending_cmd = "RUN_ALL" if self._auto_start else None
        self._abort = False
        self._status = "IDLE"

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._status_pub = self.create_publisher(String, "/poc/mission_status", 10)

        if use_gt_pose:
            self.create_subscription(PoseStamped, "/sim_ground_truth_pose", self._gt_cb, 10)
        else:
            self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)

        self.create_subscription(String, "/poc/sign_event", self._sign_cb, 10)
        self.create_subscription(PoseStamped, "/poc/parking_pose", self._park_cb, 10)
        self.create_subscription(String, "/poc/task_cmd", self._task_cmd_cb, 10)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info("poc_mission_executive ready (listening on /poc/task_cmd)")

    def _publish_status(self):
        msg = String()
        msg.data = self._status
        self._status_pub.publish(msg)

    def _set_status(self, s: str):
        self._status = s
        self._publish_status()

    def _gt_cb(self, msg: PoseStamped):
        p = msg.pose.position
        self._pose = (p.x, p.y, _quat_to_yaw(msg.pose.orientation))

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self._pose = (p.x, p.y, _quat_to_yaw(msg.pose.pose.orientation))

    def _sign_cb(self, msg: String):
        if msg.data == "STOP":
            self._stop_triggered = True

    def _park_cb(self, msg: PoseStamped):
        self._park_pose = (msg.pose.position.x, msg.pose.position.y)

    def _task_cmd_cb(self, msg: String):
        cmd = msg.data.strip()
        if cmd == "ABORT":
            self._abort = True
            self._pending_cmd = None
            self._cmd_pub.publish(Twist())
            self._set_status("ABORTED")
        elif cmd.startswith("SET_SPEED:"):
            parts = cmd.split(":")
            if len(parts) == 4:
                try:
                    self._v_nom = max(0.1, min(1.5, float(parts[1])))
                    self._w_turn = max(0.2, min(2.0, float(parts[2])))
                    self._stop_hold_sec = max(0.5, min(10.0, float(parts[3])))
                    self.get_logger().info(
                        f"Updated params: v={self._v_nom:.2f}, w={self._w_turn:.2f}, hold={self._stop_hold_sec:.1f}s"
                    )
                except ValueError:
                    pass
        elif cmd in ("RUN_ALL", "TASK_1", "TASK_2", "TASK_3", "TASK_4", "TASK_5"):
            self._abort = True
            self._pending_cmd = cmd

    def _stop_rover(self, hold_sec: float = 0.4) -> bool:
        t0 = time.time()
        while rclpy.ok() and time.time() - t0 < hold_sec:
            self._cmd_pub.publish(Twist())
            if self._abort:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return not self._abort

    def _rotate_to(self, target_yaw: float, tol: float = 0.06) -> bool:
        while rclpy.ok() and not self._abort:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._pose is None:
                continue
            err = _wrap_angle(target_yaw - self._pose[2])
            if abs(err) <= tol:
                return self._stop_rover(0.25)
            cmd = Twist()
            cmd.angular.z = max(-self._w_turn, min(self._w_turn, 1.8 * err))
            if abs(cmd.angular.z) < 0.22:
                cmd.angular.z = math.copysign(0.22, err)
            self._cmd_pub.publish(cmd)
        self._cmd_pub.publish(Twist())
        return False

    def _drive_to(self, tx: float, ty: float, tol: float = 0.08, check_stop_sign: bool = False) -> bool:
        stop_handled = False
        while rclpy.ok() and not self._abort:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._pose is None:
                continue
            if check_stop_sign and self._stop_triggered and not stop_handled:
                self.get_logger().info(f"[Task 4] STOP sign detected! Holding {self._stop_hold_sec}s...")
                self._set_status("RUNNING:TASK_4_STOP_HOLD")
                if not self._stop_rover(self._stop_hold_sec):
                    return False
                self._set_status("RUNNING:TASK_4")
                stop_handled = True

            x, y, yaw = self._pose
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist <= tol:
                return self._stop_rover(0.3)

            heading = math.atan2(dy, dx)
            e_yaw = _wrap_angle(heading - yaw)
            if abs(e_yaw) > 0.65:
                if not self._rotate_to(heading, tol=0.10):
                    return False
                continue

            cmd = Twist()
            v = self._v_nom if dist > 0.35 else max(0.12, self._v_nom * (dist / 0.35))
            cmd.linear.x = v
            cmd.angular.z = max(-0.45, min(0.45, 1.5 * e_yaw))
            self._cmd_pub.publish(cmd)
        self._cmd_pub.publish(Twist())
        return False

    def _run_task(self, name: str) -> bool:
        if name == "TASK_1":
            self._set_status("RUNNING:TASK_1")
            self.get_logger().info("=== TASK 1: Straight Nav (0,0) -> (4.0, 0.0) [01 NAV STOP] ===")
            return self._drive_to(4.0, 0.0, tol=0.03) and self._stop_rover(2.0)
        if name == "TASK_3":
            self._set_status("RUNNING:TASK_3")
            self.get_logger().info("=== TASK 3: Static Box Detour around (6.2, 0.0) ===")
            return (
                self._drive_to(5.0, 0.0, tol=0.12)
                and self._drive_to(6.2, -0.95, tol=0.15)
                and self._drive_to(8.0, 0.0, tol=0.15)
            )
        if name == "TASK_2":
            self._set_status("RUNNING:TASK_2")
            self.get_logger().info("=== TASK 2: Ramp & Uneven Terrain (8.0,2.5) -> (1.0,2.5) ===")
            return (
                self._drive_to(8.0, 2.5, tol=0.15)
                and self._drive_to(3.7, 2.5, tol=0.15)
                and self._drive_to(1.0, 2.5, tol=0.15)
            )
        if name == "TASK_4":
            self._set_status("RUNNING:TASK_4")
            self._stop_triggered = False
            self.get_logger().info("=== TASK 4: Top Lane & STOP Sign Action ===")
            return self._drive_to(1.0, 5.0, tol=0.15) and self._drive_to(
                7.0, 5.0, tol=0.15, check_stop_sign=True
            )
        if name == "TASK_5":
            self._set_status("RUNNING:TASK_5")
            tx, ty = self._park_pose if self._park_pose is not None else (8.75, 5.0)
            self.get_logger().info(f"=== TASK 5: Parking Bay Approach -> ({tx:.2f}, {ty:.2f}) ===")
            return self._drive_to(tx, ty, tol=0.05) and self._stop_rover(0.8)
        return True

    def spin_loop(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._pending_cmd is None or self._pose is None:
                continue

            cmd = self._pending_cmd
            self._pending_cmd = None
            self._abort = False

            tasks = ["TASK_1", "TASK_3", "TASK_2", "TASK_4", "TASK_5"] if cmd == "RUN_ALL" else [cmd]
            ok = True
            for t in tasks:
                if not self._run_task(t):
                    ok = False
                    break
            self._set_status("DONE" if ok else "ABORTED")


def main():
    rclpy.init()
    node = PocMissionExecutive()
    try:
        node.spin_loop()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._cmd_pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
