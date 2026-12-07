#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""二维虚拟底盘：把 /cmd_vel 积分成位姿，发布 /Odometry 与 TF map->base_link。

用途：在没有真狗时，用真实 nav2 规划器/控制器跑通"点位→沿路→到点"的闭环验收。
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class SimBase(Node):
    def __init__(self):
        super().__init__("sim_base")
        self.declare_parameter("x", 156.5)
        self.declare_parameter("y", 100.0)
        self.declare_parameter("yaw", 0.0)
        self.declare_parameter("frame", "map")
        self.x = float(self.get_parameter("x").value)
        self.y = float(self.get_parameter("y").value)
        self.yaw = float(self.get_parameter("yaw").value)
        self.frame = self.get_parameter("frame").value
        self.vx = self.wz = 0.0
        self.last = self.get_clock().now()
        self.br = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, "/Odometry", 20)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_timer(0.05, self.step)
        self.get_logger().info("sim_base 起点 (%.2f, %.2f, %.1f°)" %
                               (self.x, self.y, math.degrees(self.yaw)))

    def on_cmd(self, m):
        self.vx, self.wz = m.linear.x, m.angular.z

    def step(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9
        self.last = now
        if dt <= 0 or dt > 0.5:
            return
        # 简单单轨模型
        self.yaw += self.wz * dt
        self.x += self.vx * math.cos(self.yaw) * dt
        self.y += self.vx * math.sin(self.yaw) * dt

        od = Odometry()
        od.header.stamp = now.to_msg()
        od.header.frame_id = self.frame
        od.child_frame_id = "base_link"
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = math.sin(self.yaw / 2)
        od.pose.pose.orientation.w = math.cos(self.yaw / 2)
        od.twist.twist.linear.x = self.vx
        od.twist.twist.angular.z = self.wz
        self.pub.publish(od)

        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.frame
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.yaw / 2)
        t.transform.rotation.w = math.cos(self.yaw / 2)
        self.br.sendTransform(t)


def main():
    rclpy.init()
    n = SimBase()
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
