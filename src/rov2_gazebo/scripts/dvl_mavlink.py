#!/usr/bin/env python3
"""Feed bottom-track body velocity to ArduSub's visual odometry backend."""

import math
import time

from sensor_msgs.msg import Range
import numpy as np

from geometry_msgs.msg import TwistWithCovarianceStamped
from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

# Initial geographic reference only, shared with SITL's home.
ORIGIN = (-353632620, 1491652370, 0)


class DvlMavlink(Node):
    def __init__(self):
        super().__init__('rov2_dvl_mavlink')
        self.link = mavutil.mavlink_connection(
            'udpin:127.0.0.1:14680', source_system=1,
            source_component=mavutil.mavlink.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY)
        if self.declare_parameter('forward_ping', False).value:
            self.create_subscription(Range, '/rov2/altimeter/range', self.ping,
                                     qos_profile_sensor_data)
        self.last_ping = None
        self.last_heartbeat = None
        self.origin_confirmed = False
        self.origin_sent = -math.inf
        self.previous = None
        self.create_timer(0.02, self.read_mavlink)
        self.create_subscription(TwistWithCovarianceStamped, '/rov2/dvl/velocity',
                                 self.forward, qos_profile_sensor_data)

    def read_mavlink(self):
        now = time.monotonic()
        for _ in range(32):
            message = self.link.recv_match(blocking=False)
            if message is None:
                break
            if message.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
                continue
            if (message.get_type() == 'HEARTBEAT' and
                    message.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA):
                if self.last_heartbeat is None or now - self.last_heartbeat > 3:
                    self.origin_confirmed = False
                self.last_heartbeat = now
            elif message.get_type() == 'GPS_GLOBAL_ORIGIN':
                self.origin_confirmed = True
        if (self.last_heartbeat is not None and now - self.last_heartbeat < 3 and
                not self.origin_confirmed and now - self.origin_sent > 2):
            self.link.mav.set_gps_global_origin_send(self.link.target_system, *ORIGIN)
            self.origin_sent = now

    def ping(self, message):
        stamp = message.header.stamp
        ms = stamp.sec * 1000 + stamp.nanosec // 1000000
        now = self.get_clock().now().nanoseconds // 1000000
        if (not self.last_heartbeat or time.monotonic() - self.last_heartbeat > 3
                or not 0 <= now - ms < 300 or message.header.frame_id != 'rov2_ping_link'
                or not math.isfinite(message.range)
                or not message.min_range <= message.range <= message.max_range
                or (self.last_ping is not None and self.last_ping <= now and ms <= self.last_ping)):
            return  # do not refresh backend with a synthetic measurement
        self.last_ping = ms
        self.link.mav.distance_sensor_send(
            ms % (1 << 32), round(100 * message.min_range), round(100 * message.max_range),
            round(100 * message.range), mavutil.mavlink.MAV_DISTANCE_SENSOR_ULTRASOUND,
            20, mavutil.mavlink.MAV_SENSOR_ROTATION_NONE, 255,
            message.field_of_view, message.field_of_view, signal_quality=0)

    def forward(self, message):
        stamp = message.header.stamp
        usec = stamp.sec * 1000000 + stamp.nanosec // 1000
        v = message.twist.twist.linear
        cov = np.asarray(message.twist.covariance).reshape(6, 6)[:3, :3]
        age = self.get_clock().now().nanoseconds // 1000 - usec
        if (not 0 <= age < 300000 or not np.isfinite(cov).all() or
                not np.allclose(cov, cov.T, atol=1e-10) or
                not all(math.isfinite(a) for a in (v.x, v.y, v.z)) or
                self.last_heartbeat is None or time.monotonic() - self.last_heartbeat > 3):
            self.previous = None
            return
        eig = np.linalg.eigvalsh(cov)
        if eig[0] < -1e-10 or eig[-1] <= 0:
            self.previous = None
            return
        # Inverse of EK3_VIS_VERR_MIN/MAX interpolation for our two SITL profiles.
        sigma = math.sqrt(eig[-1])
        quality = max(0., min(100., 100. * (0.9 - sigma) / 0.8))
        previous = self.previous
        self.previous = usec
        if previous is None or not 50000 <= usec - previous <= 150000:
            return
        dt = (usec - previous) / 1000000
        # BlueOS uses VISION_POSITION_DELTA for downward DVL. ArduSub divides
        # these body-frame (FRD) deltas by dt before doing body velocity fusion.
        self.link.mav.vision_position_delta_send(
            usec, usec - previous, (0., 0., 0.), (v.x * dt, -v.y * dt, -v.z * dt), quality)


def main():
    rclpy.init()
    node = DvlMavlink()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.link.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
