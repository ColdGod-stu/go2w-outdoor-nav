#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仿真驱动：算路径 -> 跟踪 -> 记录轨迹并检查是否全程在路。

用法: python3 sim_drive.py GOAL_X GOAL_Y [OUT_JSON]
起点由 sim_base 参数决定（默认 156.5,100）。
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.action import ActionClient
from rclpy.node import Node

START = (156.5, 100.0)


def main():
    gx, gy = float(sys.argv[1]), float(sys.argv[2])
    out = sys.argv[3] if len(sys.argv) > 3 else "/tmp/sim/traj.json"

    rclpy.init()
    node = Node("sim_drive")
    pl = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    ct = ActionClient(node, FollowPath, "/follow_path")
    if not pl.wait_for_server(20.) or not ct.wait_for_server(20.):
        print("nav2 action 不可用")
        return 1

    g = ComputePathToPose.Goal()
    g.start.header.frame_id = "map"
    g.start.pose.position.x, g.start.pose.position.y = START
    g.start.pose.orientation.w = 1.0
    g.goal.header.frame_id = "map"
    g.goal.pose.position.x, g.goal.pose.position.y = gx, gy
    g.goal.pose.orientation.w = 1.0
    g.use_start = True
    f = pl.send_goal_async(g)
    rclpy.spin_until_future_complete(node, f, timeout_sec=20.)
    h = f.result()
    if h is None or not h.accepted:
        print("规划目标未被接受")
        return 1
    rf = h.get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=30.)
    path = rf.result().result.path
    pts = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
    L = sum(math.dist(pts[i - 1], pts[i]) for i in range(1, len(pts)))
    print("规划: %d 点, %.2f m (直线 %.2f m)" % (len(pts), L, math.dist(START, (gx, gy))))
    if not pts:
        print("规划失败")
        return 1

    traj = []
    stat = {"done": False, "reason": ""}

    def on_odom(m):
        p = m.pose.pose.position
        traj.append([round(p.x, 3), round(p.y, 3)])

    node.create_subscription(Odometry, "/Odometry", on_odom, 20)

    fg = FollowPath.Goal()
    fg.path = path
    fg.controller_id = "FollowPath"
    fg.goal_checker_id = "general_goal_checker"
    f2 = ct.send_goal_async(fg)
    rclpy.spin_until_future_complete(node, f2, timeout_sec=20.)
    h2 = f2.result()
    if h2 is None or not h2.accepted:
        print("跟踪目标未被接受")
        return 1
    rf2 = h2.get_result_async()
    t0 = time.time()
    while time.time() - t0 < 300:
        rclpy.spin_once(node, timeout_sec=0.05)
        if rf2.done():
            res = rf2.result()
            stat["done"] = True
            stat["reason"] = "succeeded" if res.status == 4 else "status_%d" % res.status
            break
    if not stat["done"]:
        stat["reason"] = "timeout"

    end = traj[-1] if traj else [0, 0]
    err = math.dist(end, (gx, gy))
    print("跟踪: %d 个位姿点, 结束原因 %s, 终点误差 %.3f m" % (len(traj), stat["reason"], err))
    json.dump({"start": START, "goal": [gx, gy], "planned": pts, "traj": traj,
               "reason": stat["reason"], "end_error_m": err}, open(out, "w"), indent=1)
    print("已保存", out)
    rclpy.shutdown()
    return 0 if stat["reason"] == "succeeded" else 1


if __name__ == "__main__":
    sys.exit(main())
