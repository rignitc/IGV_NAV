#!/usr/bin/env python3
"""RGB-D vision detector for ROBOFEST PoC Task 4 (STOP sign) & Task 5 (Parking zone)."""

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import tf2_ros
from tf2_geometry_msgs import do_transform_point


class PocVisionNode(Node):
    def __init__(self):
        super().__init__("poc_vision_node")
        self.declare_parameter("stop_min_dist", 0.6)
        self.declare_parameter("stop_max_dist", 2.5)
        self.declare_parameter("park_max_dist", 4.0)

        self._stop_min_d = float(self.get_parameter("stop_min_dist").value)
        self._stop_max_d = float(self.get_parameter("stop_max_dist").value)
        self._park_max_d = float(self.get_parameter("park_max_dist").value)

        self._bridge = CvBridge()
        self._depth = None
        self._fx = 615.0
        self._fy = 615.0
        self._cx = 320.0
        self._cy = 240.0

        self._tf_buf = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buf, self)

        self._sign_pub = self.create_publisher(String, "/poc/sign_event", 10)
        self._park_pub = self.create_publisher(PoseStamped, "/poc/parking_pose", 10)

        self.create_subscription(CameraInfo, "/camera/camera/color/camera_info", self._info_cb, 10)
        self.create_subscription(
            Image, "/camera/camera/aligned_depth_to_color/image_raw", self._depth_cb, 10
        )
        self.create_subscription(Image, "/camera/camera/color/image_raw", self._rgb_cb, 10)
        self.get_logger().info("poc_vision_node ready (Task 4 STOP sign + Task 5 Parking zone)")

    def _info_cb(self, msg: CameraInfo):
        if len(msg.k) >= 6 and msg.k[0] > 0.0:
            self._fx = msg.k[0]
            self._cx = msg.k[2]
            self._fy = msg.k[4]
            self._cy = msg.k[5]

    def _depth_cb(self, msg: Image):
        arr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        if arr.dtype == np.uint16:
            self._depth = arr.astype(np.float32) * 0.001
        else:
            self._depth = arr.astype(np.float32)

    def _median_depth(self, x: int, y: int, w: int, h: int) -> float | None:
        if self._depth is None:
            return None
        roi = self._depth[max(0, y) : y + h, max(0, x) : x + w]
        valid = roi[np.isfinite(roi) & (roi > 0.2) & (roi < 10.0)]
        if valid.size < 20:
            return None
        return float(np.median(valid))

    def _rgb_cb(self, msg: Image):
        bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        # Task 4: Red STOP sign detection + depth proximity gate
        m1 = cv2.inRange(hsv, np.array([0, 110, 70]), np.array([10, 255, 255]))
        m2 = cv2.inRange(hsv, np.array([170, 110, 70]), np.array([180, 255, 255]))
        red_mask = cv2.bitwise_or(m1, m2)
        contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 400:
                x, y, w, h = cv2.boundingRect(c)
                d = self._median_depth(x, y, w, h)
                if d is not None and self._stop_min_d <= d <= self._stop_max_d:
                    ev = String()
                    ev.data = "STOP"
                    self._sign_pub.publish(ev)

        # Task 5: Green marked parking zone centroid projection
        green_mask = cv2.inRange(hsv, np.array([40, 80, 60]), np.array([85, 255, 255]))
        g_contours, _ = cv2.findContours(green_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if g_contours:
            c = max(g_contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 1200:
                x, y, w, h = cv2.boundingRect(c)
                d = self._median_depth(x, y, w, h)
                if d is not None and 0.6 <= d <= self._park_max_d:
                    u = x + 0.5 * w
                    v = y + 0.5 * h
                    pt = PointStamped()
                    pt.header.frame_id = msg.header.frame_id or "camera_link"
                    pt.header.stamp = msg.header.stamp
                    # Optical -> camera_link (X forward, Y left, Z up)
                    pt.point.x = d
                    pt.point.y = -((u - self._cx) * d / self._fx)
                    pt.point.z = -((v - self._cy) * d / self._fy)
                    try:
                        tf = self._tf_buf.lookup_transform("odom", pt.header.frame_id, rclpy.time.Time())
                        odom_pt = do_transform_point(pt, tf)
                        pose = PoseStamped()
                        pose.header.frame_id = "odom"
                        pose.header.stamp = msg.header.stamp
                        pose.pose.position = odom_pt.point
                        pose.pose.orientation.w = 1.0
                        self._park_pub.publish(pose)
                    except Exception:
                        pass


def main():
    rclpy.init()
    node = PocVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
