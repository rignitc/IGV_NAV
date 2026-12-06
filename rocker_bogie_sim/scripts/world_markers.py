#!/usr/bin/env python3
"""Publish static Gazebo SDF world obstacles as MarkerArray for Foxglove/RViz."""

import math
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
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


def _load_sdf_markers(sdf_path: str) -> list[Marker]:
    markers: list[Marker] = []
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        return markers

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
        world_path = self.get_parameter("world").get_parameter_value().string_value
        self._markers = _load_sdf_markers(world_path) if world_path else []

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(MarkerArray, "/sim_world_markers", qos)
        self._timer = self.create_timer(1.0, self._publish)
        self._publish()
        self.get_logger().info(f"Publishing {len(self._markers)} world markers from {world_path}")

    def _publish(self):
        if not self._markers:
            return
        msg = MarkerArray()
        for m in self._markers:
            # Stamp 0 lets Foxglove/RViz render static markers in 'odom' without TF lookup lag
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
