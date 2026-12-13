#!/usr/bin/env python3
"""Overview symbols in world coordinates. Never publishes motion commands."""
from functools import partial
from math import atan2, cos, sin, pi

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker, MarkerArray

COLORS = "22d3ee ffb627 fa6980 49e49f b398ff ff884d 57a7ff e6ec56 f780d4 00bbae ff5050 accaff".split()


def symbols(index, pose):
    q = pose.orientation
    yaw = atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))

    def part(name, shape, color, size, z, x=0., y=0., angle=0.):
        m = Marker()
        m.header.frame_id = 'world'
        m.ns, m.id, m.type = name, index, shape
        m.lifetime.sec = 2
        m.pose.position.x = pose.position.x + x*cos(yaw) - y*sin(yaw)
        m.pose.position.y = pose.position.y + x*sin(yaw) + y*cos(yaw)
        m.pose.position.z = z
        m.pose.orientation.z = sin((yaw+angle)/2)
        m.pose.orientation.w = cos((yaw+angle)/2)
        m.scale.x, m.scale.y, m.scale.z = size
        m.color.r, m.color.g, m.color.b = [v/255 for v in bytes.fromhex(color)]
        m.color.a = 1.
        return m

    yield part('body', Marker.CYLINDER, COLORS[index], (5., 5., 1.), .65)
    for j in range(3):
        a = j*2*pi/3
        yield part(f'wheel{j}', Marker.CUBE, '121923', (.65, 1.4, 1.1),
                   .6, 2.52*cos(a), 2.52*sin(a), a)
    yield part('heading', Marker.ARROW, 'ffffff', (2.7, .55, .8), 1.6)
    label = part('number', Marker.TEXT_VIEW_FACING, 'ffffff', (1., 1., 3.6), 2., y=5.)
    label.text = f'{index+1:02d}'
    yield label


class Fleet(Node):
    def __init__(self):
        super().__init__('fleet_display')
        self.poses = {}
        self.output = self.create_publisher(MarkerArray, '/fleet/markers', 1)
        for i in range(12):
            self.create_subscription(Odometry, f'/agent_{i+1:02d}/odom',
                                     partial(self.observe, i), qos_profile_sensor_data)
        self.create_timer(.1, self.publish_fleet)

    def observe(self, i, msg):
        if msg.header.frame_id == 'world':
            self.poses[i] = msg.pose.pose

    def publish_fleet(self):
        if self.poses:
            batch = MarkerArray()
            for i, pose in self.poses.items():
                batch.markers.extend(symbols(i, pose))
            self.poses.clear()
            self.output.publish(batch)


if __name__ == '__main__':
    rclpy.init()
    node = Fleet()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
