#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仿真显示层：把路网画成 TRIANGLE_LIST（绕开 WSLg 的 Map 纹理 bug），
并把虚拟机体位姿画成箭头，供 RViz 观察。"""
import copy
import math
import os
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from PIL import Image
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
import yaml

CONFIG = Path(os.environ.get("GO2W_SIM_MAP", Path(__file__).resolve().parents[2] /
                            "maps/work_area/synthetic_corridor.yaml"))
METADATA = yaml.safe_load(CONFIG.read_text())
MAP = CONFIG.parent / METADATA["image"]
OX, OY, _ = METADATA["origin"]
RES = METADATA["resolution"]


def build_rects():
    arr = np.array(Image.open(MAP))
    H, W = arr.shape
    free = arr >= 250
    rects = []
    rows = free.tolist()
    for r in range(H):
        row = rows[r]
        c = 0
        y_lo = OY + (H - r - 1) * RES
        y_hi = OY + (H - r) * RES
        while c < W:
            if row[c]:
                c0 = c
                while c < W and row[c]:
                    c += 1
                rects.append((OX + c0 * RES, y_lo, OX + c * RES, y_hi))
            else:
                c += 1
    return rects


class View(Node):
    def __init__(self):
        super().__init__("sim_view")
        self.tf = Buffer()
        TransformListener(self.tf, self)
        # 视图参考帧：把地图中心 (150,130) 平移到原点，便于观察
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = 'map_view'
        st.child_frame_id = 'map'
        st.transform.translation.x = 150.0
        st.transform.translation.y = 130.0
        st.transform.rotation.w = 1.0
        StaticTransformBroadcaster(self).sendTransform(st)
        self.pub = self.create_publisher(MarkerArray, "/sim/view", 10)
        rects = build_rects()
        pts = []
        for x0, y0, x1, y1 in rects:
            tri = [(x0, y0), (x1, y0), (x1, y1), (x0, y0), (x1, y1), (x0, y1)]
            pts += [Point(x=a, y=b, z=0.02) for a, b in tri]
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = "roads", 0, Marker.TRIANGLE_LIST, Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        m.pose.orientation.w = 1.0
        m.points = pts
        self.roads = m
        self.get_logger().info("路网矩形 %d 个，顶点 %d 个" % (len(rects), len(pts)))
        self.create_timer(0.2, self.tick)

    def tick(self):
        arr = MarkerArray()
        r = copy.deepcopy(self.roads)
        r.header.stamp = self.get_clock().now().to_msg()
        arr.markers.append(r)
        try:
            tr = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
            p = tr.transform.translation
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            body = Marker()
            body.header.frame_id = "map"
            body.header.stamp = r.header.stamp
            body.ns, body.id, body.type, body.action = "robot", 1, Marker.ARROW, Marker.ADD
            body.pose.position.x, body.pose.position.y, body.pose.position.z = p.x, p.y, 0.3
            body.pose.orientation.z = math.sin(yaw / 2)
            body.pose.orientation.w = math.cos(yaw / 2)
            body.scale.x, body.scale.y, body.scale.z = 0.7, 0.15, 0.2
            body.color.r, body.color.g, body.color.b, body.color.a = 1.0, 0.35, 0.1, 1.0
            arr.markers.append(body)
        except Exception:
            pass
        self.pub.publish(arr)


def main():
    rclpy.init()
    n = View()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
