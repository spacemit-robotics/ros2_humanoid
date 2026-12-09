# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Verify the converter process, including the G1 default coordinate change."""

import math
import os
import signal
import subprocess
import time

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


def sample(stamp, x=2.0, y=3.0, yaw=0.4):
    message = Odometry()
    message.header.frame_id = 'camera_init'
    message.child_frame_id = 'body'
    message.header.stamp.sec = int(stamp)
    message.header.stamp.nanosec = round((stamp - int(stamp)) * 1e9)
    message.pose.pose.position.x = x
    message.pose.pose.position.y = y
    message.pose.pose.position.z = 0.3
    # Nonzero roll/pitch and a nonunit quaternion exercise conversion before
    # projection and normalization, rather than a yaw-only special case.
    r, p = 0.2, -0.3
    cr, sr, cp, sp, cy, sy = (
        math.cos(r/2), math.sin(r/2), math.cos(p/2),
        math.sin(p/2), math.cos(yaw/2), math.sin(yaw/2))
    q = message.pose.pose.orientation
    q.x = 2 * (sr*cp*cy - cr*sp*sy)
    q.y = 2 * (cr*sp*cy + sr*cp*sy)
    q.z = 2 * (cr*cp*sy - sr*sp*cy)
    q.w = 2 * (cr*cp*cy + sr*sp*sy)
    for row in range(6):
        for column in range(6):
            message.pose.covariance[row*6 + column] = (
                (row + 1) * (column + 1) * 0.001 + (0.1 if row == column else 0))
    return message


class Runtime:

    def __init__(self, tmp_path, flip_yz):
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('fastlio_converter_test', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.odometry = []
        self.transforms = []
        self.publisher = self.node.create_publisher(
            Odometry, '/fastlio_test/input', qos_profile_sensor_data)
        self.subscriptions = [
            self.node.create_subscription(
                Odometry, '/fastlio_test/output', self.odometry.append, 100),
            self.node.create_subscription(
                TFMessage, '/fastlio_test/tf', self.transforms.append, 100),
        ]
        self.log = (tmp_path / 'converter.log').open('w+')
        args = [os.environ['FASTLIO_ODOM_EXECUTABLE'], '--ros-args',
                '-p', 'input_topic:=/fastlio_test/input',
                '-p', 'output_topic:=/fastlio_test/output',
                '-r', '/tf:=/fastlio_test/tf']
        # The default case deliberately leaves flip_yz and tf_stamp_source unset.
        if not flip_yz:
            args += ['-p', 'flip_yz:=false']
        self.process = subprocess.Popen(
            args, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def wait(self, predicate, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
            assert self.process.poll() is None, self.logs()
            if predicate():
                return
        pytest.fail('Converter did not produce the expected data: ' + self.logs())

    def logs(self):
        self.log.flush()
        self.log.seek(0)
        return self.log.read()

    def connect(self):
        self.wait(lambda: self.publisher.get_subscription_count() > 0)
        # Graph discovery can precede the output DDS endpoint match. Probe both
        # output topics before sending the one-shot samples under test. A
        # different input frame makes the first real sample reset velocity.
        for index in range(100):
            probe = sample(1.0 + index * 0.01)
            probe.header.frame_id = 'discovery_probe'
            self.publisher.publish(probe)
            deadline = time.monotonic() + 0.05
            while time.monotonic() < deadline:
                self.executor.spin_once(timeout_sec=0.01)
                assert self.process.poll() is None, self.logs()
                if (self.odometry and self.transforms and
                        self.odometry[-1].header.stamp == probe.header.stamp and
                        self.transforms[-1].transforms[0].header.stamp == probe.header.stamp):
                    self.odometry.clear()
                    self.transforms.clear()
                    return
        pytest.fail('Converter output endpoints did not connect: ' + self.logs())

    def send(self, message):
        count = len(self.odometry)
        self.publisher.publish(message)
        self.wait(lambda: len(self.odometry) > count and len(self.transforms) > count)
        result = self.odometry[-1]
        transform = self.transforms[-1].transforms[0]
        assert transform.header == result.header
        assert transform.child_frame_id == result.child_frame_id
        assert transform.transform.translation.x == result.pose.pose.position.x
        assert transform.transform.translation.y == result.pose.pose.position.y
        assert transform.transform.translation.z == result.pose.pose.position.z
        assert transform.transform.rotation == result.pose.pose.orientation
        return result

    def discard(self, message):
        count = len(self.odometry)
        self.publisher.publish(message)
        end = time.monotonic() + 0.15
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.01)
        assert len(self.odometry) == count
        assert len(self.transforms) == count
        assert self.process.poll() is None, self.logs()

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        self.log.close()
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


@pytest.fixture(params=[True, False], ids=['g1-default', 'already-flu'])
def runtime(request, tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(140 + os.getpid() % 50))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rt = Runtime(tmp_path, request.param)
    try:
        rt.connect()
        yield rt, -1 if request.param else 1
    finally:
        rt.close()


def assert_reset(message):
    assert message.twist.twist.linear.x == 0
    assert message.twist.twist.linear.y == 0
    assert message.twist.twist.angular.z == 0
    for axis in (0, 1, 5):
        assert message.twist.covariance[axis*7] == 1e6


def test_pose_covariance_velocity_and_measurement_stamp(runtime):
    rt, sign = runtime
    first = sample(100.0)
    result = rt.send(first)
    assert result.header.frame_id == 'odom'
    assert result.child_frame_id == 'base_footprint'
    assert result.header.stamp == first.header.stamp
    assert result.pose.pose.position.x == 2.0
    assert result.pose.pose.position.y == sign * 3.0
    assert result.pose.pose.position.z == 0
    assert result.pose.pose.orientation.x == 0
    assert result.pose.pose.orientation.y == 0
    assert result.pose.pose.orientation.z == pytest.approx(math.sin(sign * 0.4 / 2))
    assert result.pose.pose.orientation.w == pytest.approx(math.cos(0.4 / 2))
    for row in range(6):
        for column in range(6):
            expected = 0
            if row in (0, 1, 5) and column in (0, 1, 5):
                expected = first.pose.covariance[row*6 + column]
                expected *= (1 if row == 0 else sign) * (1 if column == 0 else sign)
            assert result.pose.covariance[row*6 + column] == pytest.approx(expected)
    assert_reset(result)

    second = sample(100.5, x=2.2, y=3.1, yaw=0.6)
    result = rt.send(second)
    assert result.header.stamp == second.header.stamp
    yaw = sign * 0.6
    assert result.twist.twist.linear.x == pytest.approx(
        math.cos(yaw) * 0.4 + math.sin(yaw) * sign * 0.2)
    assert result.twist.twist.linear.y == pytest.approx(
        -math.sin(yaw) * 0.4 + math.cos(yaw) * sign * 0.2)
    assert result.twist.twist.angular.z == pytest.approx(sign * 0.4)
    assert list(result.twist.covariance[::7]) == [0.1, 0.1, 1e6, 1e6, 1e6, 0.1]


def test_yaw_wraparound(runtime):
    rt, sign = runtime
    rt.send(sample(100.0, yaw=math.radians(179)))
    result = rt.send(sample(100.5, yaw=math.radians(-179)))
    assert result.twist.twist.angular.z == pytest.approx(sign * math.radians(4))


def test_time_resets_duplicates_and_invalid_samples(runtime):
    rt, _ = runtime
    first = sample(100.0)
    rt.send(first)
    rt.discard(first)
    for field in ('position', 'orientation'):
        invalid = sample(100.25)
        setattr(getattr(invalid.pose.pose, field), 'z', math.nan)
        rt.discard(invalid)
    valid = rt.send(sample(100.5, x=2.2))
    assert valid.twist.twist.linear.x != 0
    assert_reset(rt.send(sample(102.0)))
    assert_reset(rt.send(sample(90.0)))
    changed = sample(90.0)
    changed.header.frame_id = 'new_world'
    assert_reset(rt.send(changed))
