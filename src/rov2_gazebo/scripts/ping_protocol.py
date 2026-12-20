#!/usr/bin/env python3
"""Serve Gazebo sonar measurements to Blue Robotics Ping Viewer over UDP."""

import math
import socket
from struct import Struct, pack, unpack
from time import monotonic

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, Range
from sensor_msgs_py.point_cloud2 import read_points

from ping360_acoustics import (
    AZIMUTH_SAMPLES, DEFAULTS, ELEVATION_SAMPLES, MAX_RANGE, MIN_RANGE, SOUND_SPEED,
    Ping360Acoustics, sample_spacing,
)


HEADER = Struct('<2sHHBB')
ACK, NACK, DEVICE_INFO, PROTOCOL_VERSION, REQUEST = 1, 2, 4, 5, 6
PING1D_PROFILE, PING1D_START, PING1D_STOP = 1300, 1400, 1401
PING360_DATA, PING360_AUTO_DATA = 2300, 2301
PING360_TRANSDUCER, PING360_AUTO, PING360_MOTOR_OFF = 2601, 2602, 2903
TRANSDUCER = Struct('<BBHHHHHBB')
AUTO_TRANSMIT = Struct('<BBHHHHHHBB')


def frames(datagram):
    offset = 0
    while offset + HEADER.size + 2 <= len(datagram):
        magic, length, message, source, destination = HEADER.unpack_from(datagram, offset)
        end = offset + HEADER.size + length
        if magic != b'BR' or end + 2 > len(datagram):
            return
        checksum, = unpack('<H', datagram[end:end + 2])
        if checksum == (sum(datagram[offset:end]) & 0xffff):
            yield message, source, destination, datagram[offset + HEADER.size:end]
        offset = end + 2


def echo_profile(count, start, length, distance):
    """Place a simple pulse at the first geometric return."""
    samples = bytearray(count)
    if math.isfinite(distance) and start <= distance < start + length:
        center = int(count * (distance - start) / length)
        for offset, power in enumerate((35, 115, 230, 115, 35), start=-2):
            if 0 <= center + offset < count:
                samples[center + offset] = power
    return bytes(samples)


class PingEndpoint:
    def __init__(self, address, port, device_type, firmware):
        self.address = address
        self.device_type = device_type
        self.device_id = device_type
        self.firmware = firmware
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind((address, port))
            self.socket.setblocking(False)
        except OSError:
            self.socket.close()
            raise

    def send(self, peer, message, payload=b''):
        address, destination = peer
        packet = HEADER.pack(b'BR', len(payload), message, self.device_id, destination) + payload
        try:
            self.socket.sendto(packet + pack('<H', sum(packet) & 0xffff), address)
        except (BlockingIOError, ConnectionRefusedError):
            pass

    def service(self, now):
        for _ in range(16):
            try:
                datagram, address = self.socket.recvfrom(4096)
            except (BlockingIOError, ConnectionRefusedError):
                break
            if address[0] != self.address:
                continue
            for message, source, destination, payload in frames(datagram):
                if destination not in (0, self.device_id, 255):
                    continue
                peer = (address, source)
                if message == REQUEST and len(payload) == 2:
                    message, = unpack('<H', payload)
                    payload = b''
                if message == DEVICE_INFO and not payload:
                    self.send(peer, DEVICE_INFO, pack('<6B', self.device_type, 1, *self.firmware, 0))
                elif message == PROTOCOL_VERSION and not payload:
                    self.send(peer, PROTOCOL_VERSION, pack('<4B', 1, 1, 0, 0))
                else:
                    self.handle(peer, message, payload)

        self.stream(now)

    def nack(self, peer, message):
        self.send(peer, NACK, pack('<H', message) + b'Unsupported simulation request')


class PingAltimeter(PingEndpoint):
    def __init__(self, address, maximum):
        super().__init__(address, 9090, 1, (2, 0, 0))
        self.maximum_mm = round(maximum * 1000)
        self.start = 0
        self.length = self.maximum_mm
        self.speed = 1500000
        self.automatic = 1
        self.interval = 200
        self.gain = 0
        self.enabled = 1
        self.distance = math.inf
        self.received = -math.inf
        self.ping_number = 0
        self.stream_peer = None
        self.next_send = 0.0
        self.sent_ping = None

    def update(self, reading):
        self.distance = reading.range
        self.received = monotonic()
        self.ping_number = (self.ping_number + 1) & 0xffffffff

    def measurement(self, now):
        distance = self.distance
        if self.enabled and now - self.received < 2 and math.isfinite(distance):
            mm = round(distance * 1000)
            if self.start <= mm < self.start + self.length:
                return mm, 100
        return 0, 0

    def read(self, message, now):
        settings = {
            1200: ('<BBHH', (1, 1, *self.firmware[:2])),
            1201: ('<B', (self.device_id,)),
            1202: ('<H', (5000,)),
            1203: ('<I', (self.speed,)),
            1204: ('<II', (self.start, self.length)),
            1205: ('<B', (self.automatic,)),
            1206: ('<H', (self.interval,)),
            1207: ('<I', (self.gain,)),
            1208: ('<H', (100,)),
            1210: ('<HHHHBB', (*self.firmware[:2], 5000, self.interval, self.gain, self.automatic)),
            1213: ('<H', (2000,)),
            1214: ('<H', (2000,)),
            1215: ('<B', (self.enabled,)),
        }
        if message in settings:
            fmt, values = settings[message]
            return pack(fmt, *values)
        distance, confidence = self.measurement(now)
        if message == 1211:
            return pack('<IB', distance, confidence)
        if message in (1212, PING1D_PROFILE):
            payload = pack('<IHHIIII', distance, confidence, 100, self.ping_number,
                           self.start, self.length, self.gain)
            if message == PING1D_PROFILE:
                profile = echo_profile(200, self.start, self.length, distance if confidence else math.inf)
                payload += pack('<H', len(profile)) + profile
            return payload
        return None

    def handle(self, peer, message, payload):
        if not payload:
            response = self.read(message, monotonic())
            if response is not None:
                self.send(peer, message, response)
                return
        if message in (PING1D_START, PING1D_STOP) and payload == pack('<H', PING1D_PROFILE):
            self.stream_peer = peer if message == PING1D_START else None
            self.sent_ping = None
            return
        if message == 1001 and len(payload) == 8:
            start, length = unpack('<II', payload)
            self.start = min(start, self.maximum_mm - 1)
            self.length = max(1, min(length, self.maximum_mm - self.start))
            self.send(peer, 1204, self.read(1204, 0))
            return
        setting = {
            1002: ('<I', 'speed', 1203, 1, 10000000),
            1003: ('<B', 'automatic', 1205, 0, 1),
            1004: ('<H', 'interval', 1206, 1, 65535),
            1005: ('<B', 'gain', 1207, 0, 6),
            1006: ('<B', 'enabled', 1215, 0, 1),
        }.get(message)
        if setting and len(payload) == Struct(setting[0]).size:
            fmt, name, response, minimum, maximum = setting
            value, = unpack(fmt, payload)
            setattr(self, name, max(minimum, min(maximum, value)))
            self.send(peer, response, self.read(response, 0))
            return
        self.nack(peer, message)

    def stream(self, now):
        if (self.stream_peer and self.enabled and self.ping_number != self.sent_ping
                and now - self.received < 2 and now >= self.next_send):
            self.send(self.stream_peer, PING1D_PROFILE, self.read(PING1D_PROFILE, now))
            self.next_send = now + self.interval / 1000
            self.sent_ping = self.ping_number


class Ping360(PingEndpoint):
    def __init__(self, address, acoustics, scan_publisher):
        super().__init__(address, 9092, 2, (3, 4, 0))
        self.acoustics = acoustics
        self.scan_publisher = scan_publisher
        self.received = -math.inf
        self.angle = 200
        self.settings = (1, 0, 40, 1000, 750, 800)
        self.auto_settings = None
        self.auto_peer = None
        self.next_send = 0.0
        self.direction = 1

    def update(self, scan):
        if (scan.height, scan.width) != (ELEVATION_SAMPLES, AZIMUTH_SAMPLES):
            return
        xyz = read_points(scan, field_names=('x', 'y', 'z', 'intensity'))
        points = np.stack((xyz['x'], xyz['y'], xyz['z']), axis=-1)
        points = points.reshape(scan.height, scan.width, 3)
        if self.acoustics.update(points):
            self.received = monotonic()
        if self.scan_publisher.get_subscription_count() > 0:
            # Preserve the original 401-sample horizontal geometry topic.
            horizontal = LaserScan()
            horizontal.header = scan.header
            horizontal.angle_min = -math.pi
            horizontal.angle_max = math.pi
            horizontal.angle_increment = math.radians(0.9)
            horizontal.range_min = MIN_RANGE
            horizontal.range_max = MAX_RANGE
            step = (AZIMUTH_SAMPLES - 1) // 400
            center = ELEVATION_SAMPLES // 2
            ranges = np.linalg.norm(points[center, ::step], axis=-1)
            horizontal.ranges = np.where(ranges < MIN_RANGE, -np.inf,
                                         np.where(ranges < MAX_RANGE, ranges, np.inf)).tolist()
            intensity = xyz['intensity'].reshape(scan.height, scan.width)
            horizontal.intensities = intensity[center, ::step].tolist()
            self.scan_publisher.publish(horizontal)

    def reply(self, peer, transmit, automatic=False):
        mode, gain, duration, period, frequency, count = self.settings
        data = b''
        if transmit:
            if monotonic() - self.received >= 2:
                self.acoustics.frame = None
            data = self.acoustics.profile(self.angle, gain, duration, period, frequency, count)
        head = pack('<BBHHHH', mode, gain, self.angle, duration, period, frequency)
        if automatic:
            head += pack('<HHBB', *self.auto_settings)
        payload = head + pack('<HH', count, len(data)) + data
        self.send(peer, PING360_AUTO_DATA if automatic else PING360_DATA, payload)

    @staticmethod
    def valid(settings):
        mode, gain, duration, period, frequency, count = settings
        return (mode == 1 and 0 <= gain <= 2 and 1 <= duration <= 1000
                and 80 <= period <= 40000 and 500 <= frequency <= 1000 and 200 <= count <= 1200)

    def handle(self, peer, message, payload):
        if message == PING360_DATA and not payload:
            self.reply(peer, False)
            return
        if message == PING360_MOTOR_OFF and not payload:
            self.auto_peer = None
            self.send(peer, ACK, pack('<H', message))
            return
        if message == PING360_TRANSDUCER and len(payload) == TRANSDUCER.size:
            mode, gain, angle, duration, period, frequency, count, transmit, _ = TRANSDUCER.unpack(payload)
            settings = (mode, gain, duration, period, frequency, count)
            if self.valid(settings) and angle < 400 and transmit <= 1:
                self.settings = settings
                self.angle = angle
                self.auto_peer = None
                self.reply(peer, bool(transmit))
                return
        if message == PING360_AUTO and len(payload) == AUTO_TRANSMIT.size:
            args = AUTO_TRANSMIT.unpack(payload)
            start, stop, steps, delay = args[6:]
            if self.valid(args[:6]) and start < 400 and stop < 400 and 1 <= steps <= 10 and delay <= 100:
                self.settings = args[:6]
                self.auto_settings = args[6:]
                self.angle = start
                self.direction = 1
                self.auto_peer = peer
                self.next_send = 0.0
                return
        self.nack(peer, message)

    def stream(self, now):
        if self.auto_peer and now >= self.next_send:
            self.reply(self.auto_peer, True, automatic=True)
            start, stop, steps, delay = self.auto_settings
            sector = (stop - start) % 400
            if sector == 399:
                self.angle = (self.angle + steps) % 400
            elif sector:
                progress = (self.angle - start) % 400
                if progress == sector:
                    self.direction = -1
                elif progress == 0:
                    self.direction = 1
                progress = max(0, min(sector, progress + self.direction * steps))
                self.angle = (start + progress) % 400
            _, _, duration, period, _, count = self.settings
            listen = 2 * sample_spacing(period) * count / SOUND_SPEED
            self.next_send = now + max(0.01, listen + duration * 1e-6) + delay / 1000


class PingProtocol(Node):
    def __init__(self):
        super().__init__('rov2_ping_protocol')
        self.endpoints = []

    def start(self):
        ping1d = self.declare_parameter('ping1d', False).value
        ping360 = self.declare_parameter('ping360', False).value
        maximum = self.declare_parameter('ping1d_max_range', 8.0).value
        address = self.declare_parameter('address', '127.0.0.1').value
        if ping1d:
            endpoint = PingAltimeter(address, maximum)
            self.endpoints.append(endpoint)
            self.create_subscription(Range, '/rov2/altimeter/range', endpoint.update, qos_profile_sensor_data)
            self.get_logger().info(f'Ping Altimeter (Ping1D) on UDP {address}:9090')
        if ping360:
            calibration = {
                key: self.declare_parameter(f'ping360_acoustics.{key}', value).value
                for key, value in DEFAULTS.items()
            }
            scan_publisher = self.create_publisher(LaserScan, '/rov2/ping360/scan', 10)
            endpoint = Ping360(address, Ping360Acoustics(**calibration), scan_publisher)
            self.endpoints.append(endpoint)
            self.create_subscription(
                PointCloud2, '/rov2/ping360/scan/points', endpoint.update, qos_profile_sensor_data)
            self.get_logger().info(f'Ping360 on UDP {address}:9092')
        self.create_timer(0.01, self.service)

    def service(self):
        now = monotonic()
        for endpoint in self.endpoints:
            endpoint.service(now)


def main():
    rclpy.init()
    node = PingProtocol()
    try:
        node.start()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for endpoint in node.endpoints:
            endpoint.socket.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
