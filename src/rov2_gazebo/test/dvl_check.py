#!/usr/bin/env python3
"""Exercise DVL and EKF3 on the DVL SITL launch; this owns MAVLink UDP 14679."""

import csv
import math
from pathlib import Path
import subprocess
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from pymavlink import mavutil
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Range


def stamp(t):
    return t.sec + t.nanosec * 1e-9


def save(path, rows):
    if rows:
        with path.open('w', newline='') as output:
            writer = csv.writer(output)
            writer.writerows(rows)


def main(path):
    path.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('rov2_dvl_check')
    link = mavutil.mavlink_connection('udpin:127.0.0.1:14679', source_system=255)
    mav = mavutil.mavlink
    telemetry = {}
    phase = 'startup'
    latest_clock = 0.
    truth = [('phase', 'sim_s', 'wall_s', 'east', 'north', 'up', 'qx', 'qy', 'qz', 'qw')]
    dvl = [('phase', 'sim_s', 'receipt_sim_s', 'wall_s', 'vx_flu', 'vy_flu', 'vz_flu')]
    ekf = [('phase', 'receipt_sim_s', 'wall_s', 'boot_s', 'north', 'east', 'down',
            'vn', 've', 'vd', 'flags')]
    ranges = [('phase', 'sim_s', 'slant_range_m')]
    camera = [('phase', 'sim_s', 'wall_s')]
    lock = [('phase', 'sim_s', 'state', 'locked_beams')]
    global_pos = [('phase', 'receipt_sim_s', 'lat', 'lon', 'relative_alt_mm')]
    statuses = [('phase', 'sim_s', 'type', 'payload')]

    def clock(msg):
        nonlocal latest_clock
        latest_clock = stamp(msg.clock)

    def odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        truth.append((phase, stamp(msg.header.stamp), time.monotonic(), p.x, p.y, p.z,
                      q.x, q.y, q.z, q.w))

    def velocity(msg):
        v = msg.twist.twist.linear
        dvl.append((phase, stamp(msg.header.stamp), latest_clock, time.monotonic(),
                    v.x, v.y, v.z))

    def lock_status(msg):
        for status in msg.status:
            lock.append((phase, stamp(msg.header.stamp), status.message, status.values[0].value))

    node.create_subscription(DiagnosticArray, '/rov2/dvl/status', lock_status, qos_profile_sensor_data)
    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', odom, qos_profile_sensor_data)
    node.create_subscription(TwistWithCovarianceStamped, '/rov2/dvl/velocity', velocity,
                             qos_profile_sensor_data)
    node.create_subscription(Range, '/rov2/dvl/bottom_range',
                             lambda msg: ranges.append((phase, stamp(msg.header.stamp), msg.range)),
                             qos_profile_sensor_data)
    node.create_subscription(Image, '/rov2/camera/image_raw',
                             lambda msg: camera.append((phase, stamp(msg.header.stamp), time.monotonic())),
                             qos_profile_sensor_data)

    def command(num, *args):
        link.mav.command_long_send(link.target_system, 1, num, 0,
                                   *args, *([0] * (7 - len(args))))

    def operate(seconds, x=0, y=0, z=500, yaw=0):
        until = time.monotonic() + seconds
        last_send = last_hb = -math.inf
        while time.monotonic() < until:
            now = time.monotonic()
            if link.target_system and now - last_hb > 0.8:
                link.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last_hb = now
            if link.target_system and now - last_send > 0.05:
                link.mav.manual_control_send(link.target_system, x, y, z, yaw, 0)
                last_send = now
            rclpy.spin_once(node, timeout_sec=0.003)
            for _ in range(40):
                msg = link.recv_match(blocking=False)
                if msg is None:
                    break
                if msg.get_srcComponent() != 1:
                    continue
                kind = msg.get_type()
                telemetry[kind] = msg
                if kind == 'LOCAL_POSITION_NED':
                    ekf.append((phase, latest_clock, now, msg.time_boot_ms / 1000,
                                msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz,
                                getattr(telemetry.get('EKF_STATUS_REPORT'), 'flags', 0)))
                if kind == 'GLOBAL_POSITION_INT':
                    global_pos.append((phase, latest_clock, msg.lat, msg.lon, msg.relative_alt))
                if kind in ('STATUSTEXT', 'COMMAND_ACK', 'GPS_GLOBAL_ORIGIN', 'PARAM_VALUE'):
                    statuses.append((phase, latest_clock, kind, str(msg)))

    def stage(name, seconds, **commands):
        nonlocal phase
        phase = name
        operate(seconds, **commands)
        print(name, 'sim', round(latest_clock, 2), 'dvl', dvl[-1][-3:] if len(dvl) > 1 else None,
              'ekf', ekf[-1][4:7] if len(ekf) > 1 else None, flush=True)

    def bottom(height):
        result = subprocess.run(
            ['gz', 'service', '-s', '/world/underwater/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '2000',
             '--req', f'name: "sea_bottom", position: {{z: {height}}}, orientation: {{w: 1}}'],
            text=True, capture_output=True, timeout=4, check=True)
        if 'data: true' not in result.stdout:
            raise RuntimeError(result.stdout + result.stderr)

    try:
        operate(5)
        assert 'HEARTBEAT' in telemetry, 'SITL heartbeat missing'
        for msg_id, period in [(32, 50000), (193, 200000), (33, 200000)]:
            command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, period)
        for name in ('AHRS_EKF_TYPE', 'EK3_ENABLE', 'GPS1_TYPE', 'GPS2_TYPE', 'SIM_GPS1_ENABLE',
                     'SIM_GPS2_ENABLE', 'EK3_SRC1_POSXY', 'EK3_SRC1_VELXY', 'EK3_SRC1_POSZ',
                     'EK3_SRC1_VELZ', 'EK3_SRC1_YAW', 'VISO_TYPE', 'VISO_DELAY_MS', 'VISO_POS_Z'):
            link.mav.param_request_read_send(link.target_system, 1, name.encode(), -1)
            operate(.08)
        stage('warmup', 12)
        command(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 19)
        operate(2)
        assert telemetry['HEARTBEAT'].custom_mode == 19, 'Could not switch to Manual'
        command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        operate(3)
        assert telemetry['HEARTBEAT'].base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED, statuses[-10:]
        stage('initial_dive', 3, z=280)
        command(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 2)
        operate(2)
        assert telemetry['HEARTBEAT'].custom_mode == 2, 'Could not switch to Depth Hold'
        stage('stationary', 14)
        stage('forward', 5, x=450)
        stage('coast_forward', 3)
        stage('reverse', 5, x=-450)
        stage('coast_reverse', 3)
        stage('right', 5, y=430)
        stage('left', 5, y=-430)
        stage('dive', 5, z=260)
        stage('rise', 5, z=670)
        stage('coast_vertical', 2)
        stage('yaw', 5, yaw=400)
        stage('combined', 5, x=350, y=-250, z=320, yaw=170)
        stage('settle', 3)
        bottom(-70)
        try:
            stage('bottom_lock_lost', 14)
        finally:
            bottom(-10)
        stage('bottom_lock_recovered', 13)
    finally:
        if link.target_system:
            command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            operate(1)
        for name, rows in [('gazebo', truth), ('dvl', dvl), ('ekf', ekf), ('range', ranges),
                           ('camera', camera), ('mavlink', statuses), ('lock', lock), ('global', global_pos)]:
            save(path / (name + '.csv'), rows)
        link.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]))
