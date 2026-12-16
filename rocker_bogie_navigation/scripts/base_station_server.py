#!/usr/bin/env python3
"""Lightweight ROS 2 Base Station web server (SSE telemetry + MJPEG + task/teleop API)."""

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, JointState
from std_msgs.msg import Float64MultiArray, String


def _quat_to_rpy_deg(q):
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class BaseStationNode(Node):
    def __init__(self):
        super().__init__("base_station_server")
        self.declare_parameter("port", 8080)
        self.declare_parameter("use_gt_pose", False)
        self.port = int(self.get_parameter("port").value)
        self.use_gt_pose = bool(self.get_parameter("use_gt_pose").value)

        self._lock = threading.Lock()
        self._bridge = CvBridge()
        self._last_image_msg = None
        self._last_sign = ""
        self._last_sign_ts = 0.0

        now = time.time()
        self._state = {
            "pose": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": 0.0},
            "vel": {"vx": 0.0, "wz": 0.0},
            "imu": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0},
            "wheel_cmd": [0.0] * 6,
            "wheel_meas": [0.0] * 6,
            "status": "IDLE",
            "sign": "",
            "park": None,
            "hb": {"odom": 0.0, "imu": 0.0, "cmd": 0.0, "cam": 0.0},
            "server_ts": now,
        }

        self._cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._task_cmd_pub = self.create_publisher(String, "/poc/task_cmd", 10)
        self._sign_pub = self.create_publisher(String, "/poc/sign_event", 10)

        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(Odometry, "/odometry/filtered", self._ekf_cb, 10)
        if self.use_gt_pose:
            self.create_subscription(PoseStamped, "/sim_ground_truth_pose", self._gt_cb, 10)
        self.create_subscription(Imu, "/imu/data", self._imu_cb, 10)
        self.create_subscription(Float64MultiArray, "/wheel_controller/commands", self._wcmd_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._js_cb, 10)
        self.create_subscription(String, "/poc/mission_status", self._status_cb, 10)
        self.create_subscription(String, "/poc/sign_event", self._sign_cb, 10)
        self.create_subscription(PoseStamped, "/poc/parking_pose", self._park_cb, 10)
        self.create_subscription(Image, "/camera/camera/color/image_raw", self._img_cb, 5)

        self._ekf_last = 0.0

    def _odom_cb(self, msg: Odometry):
        if self.use_gt_pose or (time.time() - self._ekf_last < 1.0):
            return
        self._update_odom(msg)

    def _ekf_cb(self, msg: Odometry):
        if self.use_gt_pose:
            return
        self._ekf_last = time.time()
        self._update_odom(msg)

    def _update_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        _, _, yaw = _quat_to_rpy_deg(msg.pose.pose.orientation)
        with self._lock:
            self._state["pose"] = {
                "x": round(p.x, 3),
                "y": round(p.y, 3),
                "z": round(p.z, 3),
                "yaw_deg": round(yaw, 1),
            }
            self._state["vel"] = {
                "vx": round(msg.twist.twist.linear.x, 3),
                "wz": round(msg.twist.twist.angular.z, 3),
            }
            self._state["hb"]["odom"] = time.time()

    def _gt_cb(self, msg: PoseStamped):
        p = msg.pose.position
        _, _, yaw = _quat_to_rpy_deg(msg.pose.orientation)
        with self._lock:
            self._state["pose"] = {
                "x": round(p.x, 3),
                "y": round(p.y, 3),
                "z": round(p.z, 3),
                "yaw_deg": round(yaw, 1),
            }
            self._state["hb"]["odom"] = time.time()

    def _imu_cb(self, msg: Imu):
        r, p, y = _quat_to_rpy_deg(msg.orientation)
        with self._lock:
            self._state["imu"] = {"roll": round(r, 1), "pitch": round(p, 1), "yaw": round(y, 1)}
            self._state["hb"]["imu"] = time.time()

    def _wcmd_cb(self, msg: Float64MultiArray):
        if len(msg.data) >= 6:
            with self._lock:
                self._state["wheel_cmd"] = [round(float(v), 2) for v in msg.data[:6]]
                self._state["hb"]["cmd"] = time.time()

    def _js_cb(self, msg: JointState):
        order = [
            "front_wheel_joint_left",
            "middle_wheel_joint_left",
            "rear_wheel_joint_left",
            "front_wheel_joint_right",
            "middle_wheel_joint_right",
            "rear_wheel_joint_right",
        ]
        vmap = {n: v for n, v in zip(msg.name, msg.velocity)} if msg.velocity else {}
        if vmap:
            with self._lock:
                self._state["wheel_meas"] = [round(float(vmap.get(n, 0.0)), 2) for n in order]

    def _status_cb(self, msg: String):
        with self._lock:
            self._state["status"] = msg.data

    def _sign_cb(self, msg: String):
        with self._lock:
            self._last_sign = msg.data
            self._last_sign_ts = time.time()

    def _park_cb(self, msg: PoseStamped):
        with self._lock:
            self._state["park"] = {
                "x": round(msg.pose.position.x, 2),
                "y": round(msg.pose.position.y, 2),
            }

    def _img_cb(self, msg: Image):
        with self._lock:
            self._last_image_msg = msg
            self._state["hb"]["cam"] = time.time()

    def get_snapshot_json(self) -> str:
        now = time.time()
        with self._lock:
            snap = dict(self._state)
            snap["sign"] = self._last_sign if (now - self._last_sign_ts < 3.0) else ""
            snap["alive"] = {k: (now - ts < 2.0) for k, ts in self._state["hb"].items()}
            snap["server_ts"] = now
        return json.dumps(snap, separators=(",", ":"))

    def get_jpeg_frame(self) -> bytes | None:
        with self._lock:
            msg = self._last_image_msg
        if msg is None:
            return None
        bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        small = cv2.resize(bgr, (480, 360))
        ok, buf = cv2.imencode(".jpg", small, [int(cv2.IMWRITE_JPEG_QUALITY), 65])
        return buf.tobytes() if ok else None

    def send_task_cmd(self, cmd: str):
        if cmd == "ABORT":
            self._cmd_vel_pub.publish(Twist())
        m = String()
        m.data = cmd
        self._task_cmd_pub.publish(m)

    def send_vel(self, vx: float, wz: float):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self._cmd_vel_pub.publish(t)

    def send_sign(self, ev: str):
        m = String()
        m.data = ev
        self._sign_pub.publish(m)


def _make_handler(node: BaseStationNode, web_dir: str):
    index_path = os.path.join(web_dir, "index.html")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            if self.path == "/" or self.path == "/index.html":
                with open(index_path, "rb") as f:
                    body = f.read()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path == "/api/stream":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while True:
                        payload = f"data: {node.get_snapshot_json()}\n\n".encode("utf-8")
                        self.wfile.write(payload)
                        self.wfile.flush()
                        time.sleep(0.125)  # 8 Hz
                except (BrokenPipeError, ConnectionResetError):
                    return

            if self.path == "/api/camera.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        jpg = node.get_jpeg_frame()
                        if jpg is not None:
                            hdr = (
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode()
                                + b"\r\n\r\n"
                            )
                            self.wfile.write(hdr + jpg + b"\r\n")
                            self.wfile.flush()
                        time.sleep(0.12)
                except (BrokenPipeError, ConnectionResetError):
                    return

            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            if self.path != "/api/cmd":
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(raw.decode("utf-8"))
                ctype = data.get("type")
                if ctype == "task":
                    node.send_task_cmd(str(data.get("cmd", "")))
                elif ctype == "vel":
                    node.send_vel(float(data.get("vx", 0.0)), float(data.get("wz", 0.0)))
                elif ctype == "sign":
                    node.send_sign(str(data.get("event", "STOP")))
            except Exception:
                self.send_error(HTTPStatus.BAD_REQUEST)
                return

            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"ok":true}')

    return Handler


def main():
    rclpy.init()
    node = BaseStationNode()
    pkg_share = get_package_share_directory("rocker_bogie_navigation")
    web_dir = os.path.join(pkg_share, "web")

    server = ThreadingHTTPServer(("0.0.0.0", node.port), _make_handler(node, web_dir))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()
    node.get_logger().info(f"Base Station UI listening on http://0.0.0.0:{node.port}")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
