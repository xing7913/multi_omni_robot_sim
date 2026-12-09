#!/usr/bin/env python3
from functools import partial
from math import atan2, cos, sin

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from avoidance import velocity


class Demo(Node):
    def __init__(self):
        super().__init__("quick_demo")
        count = self.declare_parameter("agent_count", 12).value
        self.safety = self.declare_parameter("safety_distance", 12.0).value
        self.speed = self.declare_parameter("max_speed", 5.0).value
        if count < 2 or min(self.safety, self.speed) <= 0:
            raise ValueError("Expected multiple agents and positive distance and speed")
        self.samples = [None] * count
        self.goals = [None] * count
        self.outputs = []
        for i in range(count):
            prefix = f"/agent_{i + 1:02d}"
            self.outputs.append(self.create_publisher(Twist, prefix + "/cmd_vel", 1))
            self.create_subscription(Odometry, prefix + "/odom", partial(self.observe, i),
                                     qos_profile_sensor_data)
        self.was_ready = False
        self.get_logger().info("Waiting for fresh odometry from all agents")
        self.create_timer(0.05, self.step)

    def observe(self, i, msg):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        c, s = cos(yaw), sin(yaw)
        v = msg.twist.twist.linear
        state = (pose.position.x, pose.position.y, c*v.x - s*v.y, s*v.x + c*v.y)
        stamp = msg.header.stamp
        self.samples[i] = (state, c, s, stamp.sec + stamp.nanosec * 1e-9)
        if self.goals[i] is None:
            self.goals[i] = (200 - state[0], -state[1])

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        ready = all(v and 0 <= now - v[3] <= 0.5 for v in self.samples)
        if ready != self.was_ready:
            if ready:
                self.get_logger().info("All agents ready; starting avoidance demo")
            else:
                self.get_logger().warning("Odometry stale; commanding fleet stop")
            self.was_ready = ready
        states = [v[0] for v in self.samples] if ready else []
        for i, output in enumerate(self.outputs):
            cmd = Twist()
            if ready:
                vx, vy = velocity(i, states, self.goals[i], self.safety, self.speed)
                _, c, s, _ = self.samples[i]
                cmd.linear.x = c*vx + s*vy
                cmd.linear.y = -s*vx + c*vy
            output.publish(cmd)


if __name__ == "__main__":
    rclpy.init()
    node = Demo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
