#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


class WorldMarkerPublisher(Node):

    def __init__(self):
        super().__init__('world_markers')
        qos = QoSProfile(depth=1)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = QoSReliabilityPolicy.RELIABLE
        self.pub = self.create_publisher(MarkerArray, 'world_markers', qos)
        self.timer = self.create_timer(2.0, self.publish_markers)
        self.publish_markers()

    def make_box(self, marker_id, name, x, y, z, yaw, sx, sy, sz, r, g, b, a=1.0, frame_id='map'):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'world'
        m.id = marker_id
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        half_yaw = float(yaw) / 2.0
        m.pose.orientation.z = math.sin(half_yaw)
        m.pose.orientation.w = math.cos(half_yaw)
        m.scale.x = float(sx)
        m.scale.y = float(sy)
        m.scale.z = float(sz)
        m.color.r = float(r)
        m.color.g = float(g)
        m.color.b = float(b)
        m.color.a = float(a)
        return m


    def make_cyl(self, marker_id, name, x, y, z, radius, height, r, g, b, a=1.0, frame_id='map'):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'world'
        m.id = marker_id
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.w = 1.0
        m.scale.x = float(radius) * 2.0
        m.scale.y = float(radius) * 2.0
        m.scale.z = float(height)
        m.color.r = float(r)
        m.color.g = float(g)
        m.color.b = float(b)
        m.color.a = float(a)
        return m

    def publish_markers(self):
        arr = MarkerArray()
        arr.markers.append(self.make_box(0, 'ground_plane', 0, 0, -0.001, 0.0, 100.0, 100.0, 0.002, 0.8, 0.8, 0.8))

        # Dinding pembatas arena
        arr.markers.append(self.make_box(1, 'wall_north', 0, 2.85, 0.075, 0.0, 4.2, 0.05, 0.15, 0.3, 0.3, 0.3))
        arr.markers.append(self.make_box(2, 'wall_south', 0, -2.85, 0.075, 0.0, 4.2, 0.05, 0.15, 0.3, 0.3, 0.3))
        arr.markers.append(self.make_box(3, 'wall_east', 2.1, 0, 0.075, 1.5708, 5.7, 0.05, 0.15, 0.3, 0.3, 0.3))
        arr.markers.append(self.make_box(4, 'wall_west', -2.1, 0, 0.075, 1.5708, 5.7, 0.05, 0.15, 0.3, 0.3, 0.3))

        # Obstacle interior (harus sama dengan my_world.sdf)
        arr.markers.append(self.make_box(5, 'obstacle_1', -0.9, 1.5, 0.075, 0.0, 1.8, 0.06, 0.15, 0.6, 0.2, 0.2))
        arr.markers.append(self.make_box(6, 'obstacle_2', 0.9, -1.5, 0.075, 0.0, 1.3, 0.06, 0.15, 0.6, 0.2, 0.2))
        arr.markers.append(self.make_box(7, 'obstacle_3', 1.3, 1.4, 0.075, 0.0, 0.06, 1.6, 0.15, 0.6, 0.2, 0.2))
        arr.markers.append(self.make_box(8, 'obstacle_4', -1.3, -0.6, 0.075, 0.0, 0.06, 1.1, 0.15, 0.6, 0.2, 0.2))
        arr.markers.append(self.make_box(9, 'obstacle_5', 0.6, 0.5, 0.075, 0.0, 1.0, 0.06, 0.15, 0.6, 0.2, 0.2))

        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = WorldMarkerPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
