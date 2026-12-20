"""Start an isolated Harmonic session, test reset and exercise the motor topics."""

import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


DIAGONAL = math.sqrt(0.5)
DIRECTIONS = (
    (DIAGONAL, DIAGONAL, 0), (DIAGONAL, -DIAGONAL, 0),
    (-DIAGONAL, DIAGONAL, 0), (-DIAGONAL, -DIAGONAL, 0),
    (0, 0, 1), (0, 0, 1), (0, 0, 1), (0, 0, 1),
)
ROTATION_SIGNS = (1, 1, -1, -1, 1, -1, -1, 1)
MOTIONS = (
    ('Surge', 0, (1, 1, -1, -1, 0, 0, 0, 0)),
    ('Sway', 1, (1, -1, 1, -1, 0, 0, 0, 0)),
    ('Heave', 2, (0, 0, 0, 0, 1, 1, 1, 1)),
    ('Roll', 3, (0, 0, 0, 0, -1, 1, -1, 1)),
    ('Pitch', 4, (0, 0, 0, 0, -1, -1, 1, 1)),
    ('Yaw', 5, (1, -1, -1, 1, 0, 0, 0, 0)),
)


class ThrusterTest:
    def __init__(self):
        self.logs = Path(tempfile.mkdtemp(prefix='rov2-thruster-test-'))
        self.launch = None
        self.node = rclpy.create_node('rov2_thruster_test')
        self.publishers = [
            self.node.create_publisher(Float64, f'/rov2/thrusters/t{index}/cmd_thrust', 10)
            for index in range(1, 9)
        ]
        self.odom = None
        self.joints = {}
        self.samples = []
        self.odom_subscription = self.node.create_subscription(
            Odometry, '/odom', self.on_odom, 10,
        )
        self.joint_subscription = self.node.create_subscription(
            JointState, '/joint_states', self.on_joints, 10,
        )

    def on_odom(self, msg):
        self.odom = msg
        self.samples.append((self.sim_time, msg.pose.pose.position.z))

    def on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.velocity))

    @property
    def sim_time(self):
        stamp = self.odom.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9

    @property
    def velocity(self):
        twist = self.odom.twist.twist
        return (twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z)

    def wait_for(self, ready, timeout=10):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if ready():
                return
        raise AssertionError('Timed out waiting for ROS–Gazebo data')

    def send(self, forces):
        for publisher, force in zip(self.publishers, forces):
            publisher.publish(Float64(data=float(force)))

    def stop_simulator(self):
        if self.launch is None:
            return
        try:
            if rclpy.ok():
                self.send([0.0] * 8)
        finally:
            # Only our Popen(start_new_session=True) group, even on ROS shutdown.
            for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
                try:
                    os.killpg(self.launch.pid, sig)
                except ProcessLookupError:
                    break
                deadline = time.monotonic() + grace
                while time.monotonic() < deadline:
                    self.launch.poll()
                    try:
                        os.killpg(self.launch.pid, 0)
                    except ProcessLookupError:
                        return
                    time.sleep(.1)
            self.launch.wait(timeout=2)

    def start_simulator(self):
        self.samples.clear()
        self.odom = None
        self.joints.clear()
        self.environment = os.environ.copy()
        self.environment['GZ_PARTITION'] = f'rov2_thruster_test_{os.getpid()}'
        self.environment['ROS_LOG_DIR'] = str(self.logs)
        with (self.logs / 'launch.log').open('w') as log:
            self.launch = subprocess.Popen(
                ['ros2', 'launch', 'rov2_gazebo', 'rov2_sim.launch.py', 'gui:=false'],
                stdout=log, stderr=subprocess.STDOUT, env=self.environment, start_new_session=True,
            )
        self.wait_for(lambda: self.odom is not None and len(self.joints) == 8
                      and all(p.get_subscription_count() > 0 for p in self.publishers))
        self.wait_for(lambda: self.sim_time >= .55 and max(map(abs, self.joints.values())) < 1)

    def reset(self):
        self.send([0.0] * 8)
        self.wait_for(lambda: max(map(abs, self.joints.values())) < 1)
        previous_time = self.sim_time
        response = subprocess.run([
            'gz', 'service', '-s', '/world/underwater/control',
            '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000', '--req', 'reset: {all: true}',
        ], env=self.environment, capture_output=True, text=True, check=True, timeout=5)
        assert 'data: true' in response.stdout, (response.stdout, response.stderr)
        self.wait_for(lambda: self.sim_time < previous_time - .1
                      and abs(self.odom.pose.pose.position.z + 2) < .08)
        self.samples.clear()
        self.wait_for(lambda: self.sim_time >= .55 and max(map(abs, self.joints.values())) < 1)

    def pulse(self, forces, duration):
        self.reset()
        initial_velocity = self.velocity
        self.send(forces)
        last_command = self.sim_time
        active_joints = [f'thruster{index}_joint' for index, force in enumerate(forces, 1)
                         if abs(force) >= .196]

        def repeat_command():
            nonlocal last_command
            if self.sim_time - last_command >= .04:
                self.send(forces)
                last_command = self.sim_time

        def motors_spinning():
            repeat_command()
            return all(abs(self.joints.get(name, 0.0)) > 5.0 for name in active_joints)

        try:
            self.wait_for(motors_spinning, timeout=5)
            start = self.sim_time

            def pulse_finished():
                elapsed = self.sim_time - start
                if elapsed >= duration:
                    return True
                repeat_command()
                return False

            self.wait_for(pulse_finished)
            change = tuple(after - before for before, after in zip(initial_velocity, self.velocity))
            return change, self.joints.copy()
        finally:
            self.send([0.0] * 8)

    def check_buoyancy(self, label):
        self.wait_for(lambda: self.sim_time > 26, timeout=55)
        final_depth = self.odom.pose.pose.position.z
        recent_depths = [z for stamp, z in self.samples if stamp >= self.sim_time - 2]
        variation = max(recent_depths) - min(recent_depths)
        print(f'{label}: z={final_depth:+.4f} m, 2 s variation {variation:.4f} m', flush=True)
        assert -0.08 < final_depth < -0.01 and variation < 0.02

    def run(self):
        print(f'Gazebo logs: {self.logs}', flush=True)
        self.start_simulator()
        self.check_buoyancy('Buoyancy at startup')
        self.reset()
        self.check_buoyancy('Buoyancy after Reset World')

        for index, direction in enumerate(DIRECTIONS):
            joint = f'thruster{index + 1}_joint'
            measurements = []
            for command in (8, -8):
                forces = [0] * 8
                forces[index] = command
                change, angular_velocities = self.pulse(forces, 0.26)
                along_axis = sum(v * axis for v, axis in zip(change[:3], direction))
                rotation = angular_velocities[joint]
                idle = [abs(velocity) for name, velocity in angular_velocities.items()
                        if name != joint]
                assert along_axis * command > 0.25, (joint, command, change)
                assert rotation * command * ROTATION_SIGNS[index] > 0, (joint, command, rotation)
                assert max(idle) < 1.0, (joint, idle)
                measurements.append((along_axis, rotation))
            print(
                f'T{index + 1}: +8 N Δv={measurements[0][0]:+.3f} m/s, '
                f'ω={measurements[0][1]:+.1f} rad/s; '
                f'−8 N Δv={measurements[1][0]:+.3f} m/s, '
                f'ω={measurements[1][1]:+.1f} rad/s',
                flush=True,
            )

        for name, axis, pattern in MOTIONS:
            response, _ = self.pulse([5 * sign for sign in pattern], 0.26)
            print(f'{name}: {response[axis]:+.3f} {"m/s" if axis < 3 else "rad/s"}', flush=True)
            assert response[axis] > 0.05, (name, response)

        for command, limited in ((100.0, 51.48), (-100.0, 40.21)):
            _, joints = self.pulse([command] + [0] * 7, 0.12)
            angular = abs(joints['thruster1_joint'])
            reference = math.sqrt(limited / (1000 * 0.0113 * 0.076 ** 4))
            print(f'T1 clamp {command:+.0f} N: |ω|={angular:.1f} rad/s', flush=True)
            assert math.isclose(angular, reference, rel_tol=0.04)
        _, joints = self.pulse([0.1] + [0] * 7, 0.15)
        assert abs(joints['thruster1_joint']) < 1.0
        print('T1 deadband: 0.1 N produces no propeller rotation', flush=True)


def main():
    rclpy.init()
    test = ThrusterTest()
    try:
        test.run()
    except KeyboardInterrupt:
        pass
    finally:
        test.stop_simulator()
        test.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
