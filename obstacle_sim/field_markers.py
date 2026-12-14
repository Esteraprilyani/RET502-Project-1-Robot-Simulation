#!/usr/bin/env python3
"""Publikasi MarkerArray lapangan (bola hijau/merah, jalur, batas) untuk RViz, frame 'world'."""
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from obstacle_sim import field_layout as fl

COL = {"green": (0.0, 0.75, 0.1), "red": (0.9, 0.05, 0.05), "black": (0.05, 0.05, 0.05),
       "floor": (0.92, 0.92, 0.9)}


def _m(mid, ns, typ, rgb, a=1.0):
    m = Marker()
    m.header.frame_id = "world"
    m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
    m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, a)
    m.pose.orientation.w = 1.0
    return m


class FieldMarkers(Node):
    def __init__(self):
        super().__init__("field_markers")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, "field_markers", qos)
        self.create_timer(2.0, self.publish)
        self.publish()

    def publish(self):
        arr = MarkerArray()
        i = 0
        floor = _m(i, "lantai", Marker.CUBE, COL["floor"], 1.0)
        floor.pose.position.x, floor.pose.position.y, floor.pose.position.z = 3.0, 1.5, -0.01
        floor.scale.x, floor.scale.y, floor.scale.z = fl.FIELD_W, fl.FIELD_H, 0.005
        arr.markers.append(floor)
        for side in ("left", "right"):
            for fb in fl.finish_balls(side):                      # bola finish (kuning)
                i += 1
                m = _m(i, "finish", Marker.SPHERE, (0.95, 0.8, 0.0))
                m.pose.position.x, m.pose.position.y, m.pose.position.z = (*fb, fl.BALL_R)
                m.scale.x = m.scale.y = m.scale.z = 2 * fl.BALL_R
                arr.markers.append(m)
            for g in fl.gates(side):
                for key in ("green", "red"):
                    i += 1
                    m = _m(i, "bola", Marker.SPHERE, COL[key])
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = (*g[key], fl.BALL_R)
                    m.scale.x = m.scale.y = m.scale.z = 2 * fl.BALL_R
                    arr.markers.append(m)
                i += 1
                a = _m(i, "arah_gerbang", Marker.ARROW, (0.2, 0.4, 0.9), 0.8)
                p0 = Point(x=g["mid"][0] - 0.08 * g["normal"][0], y=g["mid"][1] - 0.08 * g["normal"][1], z=0.01)
                p1 = Point(x=g["mid"][0] + 0.08 * g["normal"][0], y=g["mid"][1] + 0.08 * g["normal"][1], z=0.01)
                a.points = [p0, p1]
                a.scale.x, a.scale.y, a.scale.z = 0.006, 0.014, 0.02
                arr.markers.append(a)
                i += 1
                t = _m(i, "nama_gerbang", Marker.TEXT_VIEW_FACING, (0.1, 0.1, 0.1))
                t.pose.position.x, t.pose.position.y, t.pose.position.z = g["mid"][0], g["mid"][1], 0.09
                t.scale.z = 0.05
                t.text = g["name"]
                arr.markers.append(t)
            i += 1
            line = _m(i, "jalur", Marker.LINE_STRIP, COL["black"])
            line.scale.x = 0.012
            line.points = [Point(x=p[0], y=p[1], z=0.003) for p in fl.path(side)]
            arr.markers.append(line)
        i += 1
        border = _m(i, "batas", Marker.LINE_STRIP, COL["black"])
        border.scale.x = 0.012
        border.points = [Point(x=x, y=y, z=0.003) for x, y in
                         ((0, 0), (6, 0), (6, 3), (0, 3), (0, 0))]
        arr.markers.append(border)
        i += 1
        mid = _m(i, "batas", Marker.LINE_LIST, COL["black"])
        mid.scale.x = 0.012
        mid.points = [Point(x=3.0, y=0.0, z=0.003), Point(x=3.0, y=3.0, z=0.003)]
        arr.markers.append(mid)
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = FieldMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
