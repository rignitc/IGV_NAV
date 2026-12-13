#!/usr/bin/env python3
"""Publish Gazebo SDF world terrain mesh and obstacles as MarkerArray for Foxglove."""

import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray


def _rpy_to_quat(roll: float, pitch: float, yaw: float):
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _parse_floats(text: str, expected: int, default):
    if not text:
        return list(default)
    vals = [float(x) for x in text.strip().split()]
    return vals if len(vals) >= expected else list(default)


def _height_color(z: float) -> ColorRGBA:
    """Color terrain vertices by elevation for clear visual contrast in Foxglove."""
    c = ColorRGBA()
    c.a = 0.92
    if z < -0.005:
        c.r, c.g, c.b = 0.30, 0.28, 0.24
    elif z < 0.015:
        c.r, c.g, c.b = 0.44, 0.40, 0.32
    elif z < 0.090:
        t = (z - 0.015) / 0.075
        c.r = 0.44 + 0.34 * t
        c.g = 0.40 + 0.04 * t
        c.b = 0.32 - 0.14 * t
    else:
        t = min(1.0, (z - 0.090) / 0.27)
        c.r = 0.62 + 0.18 * t
        c.g = 0.48 + 0.14 * t
        c.b = 0.24 + 0.04 * t
    return c


def _stl_to_triangle_marker(stl_path: str, marker_id: int, stride: int = 3) -> Marker | None:
    """Load binary STL and subsample triangles for lightweight Foxglove rendering."""
    if not os.path.isfile(stl_path):
        return None
    with open(stl_path, "rb") as f:
        f.read(80)
        count_bytes = f.read(4)
        if len(count_bytes) < 4:
            return None
        n_tris = struct.unpack("<I", count_bytes)[0]
        rec_dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
        data = np.fromfile(f, dtype=rec_dtype, count=n_tris)

    tris = data["v"][::stride]
    m = Marker()
    m.header.frame_id = "odom"
    m.ns = "sim_terrain"
    m.id = marker_id
    m.type = Marker.TRIANGLE_LIST
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x = 1.0
    m.scale.y = 1.0
    m.scale.z = 1.0

    pts = []
    cols = []
    for tri in tris:
        for v in tri:
            p = Point()
            p.x, p.y, p.z = float(v[0]), float(v[1]), float(v[2])
            pts.append(p)
            cols.append(_height_color(p.z))
    m.points = pts
    m.colors = cols
    return m


def _load_sdf_markers(sdf_path: str) -> list[Marker]:
    markers: list[Marker] = []
    tree = ET.parse(sdf_path)
    world = tree.getroot().find("world")
    if world is None:
        return markers

    sdf_dir = os.path.dirname(os.path.abspath(sdf_path))

    for idx, model in enumerate(world.findall("model")):
        name = model.get("name", f"model_{idx}")
        if name == "ground_plane":
            continue

        pose_vals = _parse_floats(model.findtext("pose"), 6, [0.0] * 6)
        link = model.find("link")
        if link is None:
            continue
        visual = link.find("visual")
        if visual is None:
            continue
        geom = visual.find("geometry")
        if geom is None:
            continue

        mesh = geom.find("mesh")
        if mesh is not None:
            uri = (mesh.findtext("uri") or "").strip()
            mesh_path = uri if os.path.isabs(uri) else os.path.join(sdf_dir, uri)
            tm = _stl_to_triangle_marker(mesh_path, idx, stride=1)
            if tm is not None:
                markers.append(tm)
            continue

        m = Marker()
        m.header.frame_id = "odom"
        m.ns = "sim_world"
        m.id = idx
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pose_vals[:3]
        qx, qy, qz, qw = _rpy_to_quat(pose_vals[3], pose_vals[4], pose_vals[5])
        m.pose.orientation.x = qx
        m.pose.orientation.y = qy
        m.pose.orientation.z = qz
        m.pose.orientation.w = qw

        box = geom.find("box")
        cyl = geom.find("cylinder")
        if box is not None:
            sx, sy, sz = _parse_floats(box.findtext("size"), 3, [0.2, 0.2, 0.2])
            m.type = Marker.CUBE
            m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        elif cyl is not None:
            r = float(cyl.findtext("radius") or 0.2)
            l = float(cyl.findtext("length") or 0.2)
            m.type = Marker.CYLINDER
            m.scale.x, m.scale.y, m.scale.z = 2.0 * r, 2.0 * r, l
        else:
            continue

        mat = visual.find("material")
        rgba = _parse_floats(
            mat.findtext("diffuse") if mat is not None else "",
            4,
            [0.6, 0.45, 0.3, 1.0],
        )
        m.color.r, m.color.g, m.color.b, m.color.a = rgba[0], rgba[1], rgba[2], rgba[3]
        markers.append(m)

    return markers


class WorldMarkersNode(Node):
    def __init__(self):
        super().__init__("world_markers")
        self.declare_parameter("world", "")
        self.declare_parameter("publish_gt_tf", False)
        world_path = self.get_parameter("world").get_parameter_value().string_value
        self._publish_gt_tf = bool(self.get_parameter("publish_gt_tf").value)
        self._markers = _load_sdf_markers(world_path) if world_path else []

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(MarkerArray, "/sim_world_markers", qos)
        self._timer = self.create_timer(3.0, self._publish)
        self._publish()

        if self._publish_gt_tf:
            self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)
            self._pose_sub = self.create_subscription(
                PoseStamped, "/sim_ground_truth_pose", self._pose_cb, 10
            )
        self.get_logger().info(
            f"Publishing {len(self._markers)} world markers from {world_path} "
            f"(publish_gt_tf={self._publish_gt_tf})"
        )

    def _pose_cb(self, msg: PoseStamped):
        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = "odom"
        tf_msg.child_frame_id = "base_footprint"
        tf_msg.transform.translation.x = msg.pose.position.x
        tf_msg.transform.translation.y = msg.pose.position.y
        tf_msg.transform.translation.z = msg.pose.position.z
        tf_msg.transform.rotation = msg.pose.orientation
        self._tf_broadcaster.sendTransform(tf_msg)

    def _publish(self):
        if not self._markers:
            return
        msg = MarkerArray()
        for m in self._markers:
            m.header.stamp.sec = 0
            m.header.stamp.nanosec = 0
            msg.markers.append(m)
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = WorldMarkersNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
