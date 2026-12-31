# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Exercise the Nav2 startup gate with isolated lifecycle services."""

import os
from pathlib import Path
import runpy

from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import ManageLifecycleNodes
import pytest
import rclpy


SCRIPT = Path(__file__).resolve().parents[2] / 'scripts/g1/g1_nav2_startup.py'
Startup = runpy.run_path(str(SCRIPT))['Startup']


@pytest.mark.parametrize('scenario', [
    'ready', 'first_configured', 'partial', 'rejected', 'active', 'lost_reply'])
def test_startup(tmp_path, monkeypatch, scenario):
    """Only retry an unambiguous first-step failure. Never touch an active stack."""
    monkeypatch.setenv('ROS_DOMAIN_ID', str(120 + os.getpid() % 80))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    rclpy.init()
    node = rclpy.create_node('lifecycle_manager_navigation')
    nodes = ['controller_server', 'planner_server']
    node.declare_parameter('node_names', nodes)
    node.declare_parameter('autostart', False)
    states = dict.fromkeys(nodes, State.PRIMARY_STATE_UNCONFIGURED)
    if scenario == 'active':
        states['controller_server'] = State.PRIMARY_STATE_ACTIVE
    events = []

    def get_state(name):
        def callback(request, reply):
            reply.current_state.id = states[name]
            return reply
        return callback

    def manage(request, reply):
        assert request.command == ManageLifecycleNodes.Request.STARTUP
        events.append('start')
        if scenario == 'first_configured' and len(events) == 1:
            states['controller_server'] = State.PRIMARY_STATE_INACTIVE
        elif scenario == 'partial':
            states['controller_server'] = State.PRIMARY_STATE_ACTIVE
            states['planner_server'] = State.PRIMARY_STATE_INACTIVE
        elif scenario != 'rejected':
            reply.success = True
        return reply

    def cleanup(request, reply):
        assert request.transition.id == Transition.TRANSITION_CLEANUP
        events.append('cleanup')
        states['controller_server'] = State.PRIMARY_STATE_UNCONFIGURED
        reply.success = True
        return reply

    try:
        for name in nodes:
            node.create_service(GetState, name + '/get_state', get_state(name))
        node.create_service(ChangeState, 'controller_server/change_state', cleanup)
        node.create_service(ManageLifecycleNodes, 'lifecycle_manager_navigation/manage_nodes',
                            manage)
        startup = Startup(node)
        for parent, child in [('map', 'odom'), ('odom', 'base_footprint')]:
            tf = TransformStamped()
            tf.header.frame_id = parent
            tf.child_frame_id = child
            tf.transform.rotation.w = 1.
            startup.tf.set_transform_static(tf, 'test')
        if scenario == 'lost_reply':
            call = startup.call

            def lose_reply(client, request, seconds):
                result = call(client, request, seconds)
                if client is startup.manager:
                    raise TimeoutError('missing startup response')
                return result

            monkeypatch.setattr(startup, 'call', lose_reply)
            with pytest.raises(TimeoutError):
                startup.start()
        elif scenario in ('active', 'partial', 'rejected'):
            with pytest.raises(RuntimeError):
                startup.start()
        else:
            startup.start()
        assert events == {
            'ready': ['start'],
            'first_configured': ['start', 'cleanup', 'start'],
            'partial': ['start'],
            'rejected': ['start', 'start'],
            'active': [],
            'lost_reply': ['start'],
        }[scenario]
    finally:
        node.destroy_node()
        rclpy.shutdown()
