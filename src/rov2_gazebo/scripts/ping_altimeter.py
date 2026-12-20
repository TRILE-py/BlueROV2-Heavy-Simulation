#!/usr/bin/env python3
"""Reduce Gazebo rays to a forward Ping measurement and GCS-only telemetry."""

import math
import random

from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Range
from sensor_msgs_py.point_cloud2 import read_points


class PingAltimeter(Node):
    def __init__(self):
        super().__init__('rov2_ping_altimeter')
        self.field_of_view = math.radians(25)
        self.rng = random.Random(self.declare_parameter('seed', 2026).value)
        self.minimum = 0.3
        self.maximum = self.declare_parameter('max_range', 8.0).value
        self.cone_cosine = math.cos(self.field_of_view / 2)
        self.output = self.create_publisher(Range, '/rov2/altimeter/range', qos_profile_sensor_data)
        self.input = self.create_subscription(
            PointCloud2, '/rov2/altimeter/rays/points', self.measure, qos_profile_sensor_data)
        self.qgc = mavutil.mavlink_connection(
            'udpout:127.0.0.1:14678', source_system=1, source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER2)

    def measure(self, scan):
        # Reject the corners of the rectangular grid to model a circular beam.
        echo = math.inf
        for x, y, z in read_points(scan, field_names=('x', 'y', 'z'), skip_nans=True):
            distance = math.hypot(x, y, z)
            if 0 < distance <= self.maximum and x >= distance * self.cone_cosine:
                echo = min(echo, distance)
        msg = Range()
        msg.header.stamp = scan.header.stamp
        msg.header.frame_id = 'rov2_ping_link'
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = self.field_of_view
        msg.min_range = self.minimum
        msg.max_range = self.maximum
        if echo < self.minimum:
            msg.range = -math.inf
        elif math.isfinite(echo):
            # Approximation for simulation, not a measured accuracy specification.
            msg.range = min(self.maximum, max(self.minimum, self.rng.gauss(echo, 0.005 * echo)))
        else:
            msg.range = math.inf
        self.output.publish(msg)

        nearest_cm = round(msg.range * 100) if math.isfinite(msg.range) else (
            round(self.maximum * 100) + 1 if msg.range > 0 else 0)
        stamp = msg.header.stamp
        self.qgc.mav.distance_sensor_send(
            (stamp.sec * 1000 + stamp.nanosec // 1000000) % (1 << 32),
            round(self.minimum * 100), round(self.maximum * 100), nearest_cm,
            mavutil.mavlink.MAV_DISTANCE_SENSOR_ULTRASOUND, 20,
            mavutil.mavlink.MAV_SENSOR_ROTATION_NONE, 255, self.field_of_view, self.field_of_view,
            signal_quality=0 if math.isfinite(msg.range) else 1)


def main():
    rclpy.init()
    node = PingAltimeter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.qgc.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
