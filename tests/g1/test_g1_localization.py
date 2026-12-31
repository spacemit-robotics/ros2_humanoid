# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Test localization registration against a ROS parameter server in an isolated domain."""

import os
from pathlib import Path
import runpy
import signal
import subprocess
import time
from unittest.mock import patch

from geometry_msgs.msg import PoseWithCovarianceStamped as Pose
from launch import LaunchContext
from launch_ros.actions import Node
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rtabmap_msgs.msg import Info
from std_msgs.msg import String
from std_srvs.srv import Empty


SIFT = {'RGBD/LoopClosureReextractFeatures': 'true', 'Vis/FeatureType': '1',
        'SIFT/ContrastThreshold': '0.006'}
NORMAL = {'RGBD/LoopClosureReextractFeatures': 'false', 'Vis/FeatureType': '8',
          'SIFT/ContrastThreshold': '0.04'}


def test_launch_modes():
    """Check the real launch conditions and initial profiles without starting sensors."""
    launch = Path(__file__).resolve().parents[2] / 'launch/g1/g1_rgbd_slam.launch.py'
    with patch('launch_ros.actions.Node', wraps=Node) as node:
        runpy.run_path(str(launch))['generate_launch_description']()
    context = LaunchContext()
    for localization in ('false', 'true'):
        context.launch_configurations['localization'] = localization
        selected = [call.kwargs for call in node.call_args_list
                    if call.kwargs['executable'] in ('rtabmap', 'g1_localization_node')
                    and call.kwargs['condition'].evaluate(context)]
        slam, = [entry for entry in selected if entry['executable'] == 'rtabmap']
        params = {k: v for group in slam['parameters'] for k, v in group.items()}
        assert 'Kp/DetectorStrategy' not in params
        if localization == 'true':
            assert len(selected) == 2 and '-d' not in slam.get('arguments', [])
            assert params['Mem/IncrementalMemory'] == 'false'
            assert {key: params[key] for key in SIFT} == SIFT
        else:
            assert len(selected) == 1 and '-d' in slam['arguments']
            assert params['Mem/IncrementalMemory'] == 'true'
            assert not set(params).intersection(SIFT)


def test_registration(tmp_path, monkeypatch):
    """Verify retries, reset barriers, loss detection and atomic writes."""
    monkeypatch.setenv('ROS_DOMAIN_ID', str(120 + os.getpid() % 80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    rclpy.init()
    node = rclpy.create_node('rtabmap')
    params = dict(SIFT)
    params['Mem/IncrementalMemory'] = 'true'
    node.declare_parameters('', list(params.items()))
    info = node.create_publisher(Info, 'info', 1)
    pose = node.create_publisher(Pose, 'localization_pose', 1)
    initial = node.create_publisher(Pose, 'initialpose', 1)
    states, writes, applied = [], [], []
    node.create_subscription(String, 'g1/localization/status', lambda m: states.append(m.data), 10)

    def check_write(changes):
        batch = {p.name: p.value for p in changes}
        if 'Mem/IncrementalMemory' not in batch:
            writes.append(batch)
            if len(writes) == 1:
                return SetParametersResult(successful=False, reason='temporary failure')
        return SetParametersResult(successful=True)

    def update(request, response):
        applied.append({key: node.get_parameter(key).value for key in NORMAL})
        return response

    node.create_service(Empty, 'rtabmap/update_parameters', update)
    node.add_on_set_parameters_callback(check_write)
    proc = subprocess.Popen([os.environ['G1_LOCALIZATION_EXECUTABLE'], '--ros-args',
                             '-p', 'loss_timeout_s:=5'])

    def spin_until(condition, timeout=6):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            assert proc.poll() is None
            rclpy.spin_once(node, timeout_sec=.05)
            if condition():
                return True
        return False

    def expect(state, profile):
        assert spin_until(lambda: states[-1:] == [state]), (states, writes)
        assert {key: node.get_parameter(key).value for key in profile} == profile

    try:
        # An accidental connection to an incremental mapper must never change it.
        expect('error', SIFT)
        assert not writes
        node.set_parameters([rclpy.parameter.Parameter('Mem/IncrementalMemory', value='false')])
        expect('sift', SIFT)
        assert info.get_subscription_count() and initial.get_subscription_count()

        uncertain = Pose()
        uncertain.header.frame_id = 'map'
        uncertain.pose.covariance[35] = 9999.
        pose.publish(uncertain)
        info.publish(Info(ref_id=7))
        assert not spin_until(lambda: writes, .4)
        matched = Info(proximity_detection_id=17)
        matched.header.stamp = node.get_clock().now().to_msg()
        info.publish(matched)
        expect('error', SIFT)
        expect('orb', NORMAL)
        assert writes == [NORMAL, NORMAL]

        estimate = Pose()
        estimate.header.frame_id = 'map'
        estimate.header.stamp = node.get_clock().now().to_msg()
        initial.publish(estimate)
        expect('sift', SIFT)
        info.publish(matched)  # delayed confirmation from before the reset
        uncertain.header.stamp = node.get_clock().now().to_msg()
        uncertain.pose.covariance[35] = -1.
        pose.publish(uncertain)
        assert not spin_until(lambda: len(writes) > 3, .5)
        uncertain.pose.covariance[35] = .03
        pose.publish(uncertain)
        expect('orb', NORMAL)

        # A missed frame is harmless. A sustained loss must return to SIFT.
        info.publish(Info())
        assert not spin_until(lambda: states[-1] != 'orb', 1.)
        expect('sift', SIFT)
        assert writes == [NORMAL, NORMAL, SIFT, NORMAL, SIFT]
        matched.header.stamp = node.get_clock().now().to_msg()
        info.publish(matched)
        expect('orb', NORMAL)
        assert writes[-1] == NORMAL
        assert applied == [NORMAL, SIFT, NORMAL, SIFT, NORMAL]
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
