#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Start the G1 Nav2 lifecycle once, after discovery and localization TF are ready."""

import time

from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import ManageLifecycleNodes
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


MANAGER = 'lifecycle_manager_navigation'
UNCONFIGURED = State.PRIMARY_STATE_UNCONFIGURED
INACTIVE = State.PRIMARY_STATE_INACTIVE


class Startup:
    """Probe services without changing state, then let Nav2 manage all activation."""

    def __init__(self, node):
        self.node = node
        self.log = node.get_logger()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.params = node.create_client(GetParameters, MANAGER + '/get_parameters')
        self.manager = node.create_client(ManageLifecycleNodes, MANAGER + '/manage_nodes')
        self.cleanup = node.create_client(ChangeState, 'controller_server/change_state')
        self.clients = {}

    def wait(self, predicate, seconds, description):
        end = time.monotonic() + seconds
        while not predicate():
            if not rclpy.ok():
                raise ExternalShutdownException()
            if time.monotonic() >= end:
                raise TimeoutError('等待超时 ' + description)
            rclpy.spin_once(self.node, timeout_sec=.1)

    def call(self, client, request, seconds):
        self.wait(client.service_is_ready, seconds, client.srv_name)
        future = client.call_async(request)
        try:
            self.wait(future.done, seconds, client.srv_name)
            return future.result()
        finally:
            if not future.done():
                client.remove_pending_request(future)

    def states(self):
        # A discovered DDS service can still have an unmatched reply endpoint.
        # Prove round trips for every node before the manager's short get_state call.
        self.wait(lambda: all(c.service_is_ready() for c in self.clients.values()),
                  30, 'Nav2 get_state 服务')
        for attempt in range(3):
            pending = {name: c.call_async(GetState.Request()) for name, c in self.clients.items()}
            try:
                self.wait(lambda: all(f.done() for f in pending.values()), 3, 'Nav2 状态响应')
                return {k: f.result().current_state.id for k, f in pending.items()}
            except TimeoutError:
                missing = [k for k, f in pending.items() if not f.done()]
                for name in missing:
                    self.clients[name].remove_pending_request(pending[name])
                self.log.warning('Nav2 状态响应超时 ' + ', '.join(missing))
                if attempt == 2:
                    raise

    def start(self):
        self.log.info('等待 map → odom → base_footprint 及 Nav2 生命周期服务')
        self.wait(lambda: self.tf.can_transform('map', 'base_footprint', Time()) and
                  self.tf.can_transform('odom', 'base_footprint', Time()), 120, '地图和里程计 TF')
        self.wait(self.manager.service_is_ready, 30, self.manager.srv_name)
        request = GetParameters.Request(names=['node_names', 'autostart'])
        names, autostart = self.call(self.params, request, 10).values
        nodes = list(names.string_array_value)
        if autostart.bool_value or not nodes or nodes[0] != 'controller_server':
            raise RuntimeError('生命周期管理器配置与 G1 启动顺序不符')
        self.clients = {name: self.node.create_client(GetState, name + '/get_state')
                        for name in nodes}
        expected = dict.fromkeys(nodes, UNCONFIGURED)
        for attempt in range(2):
            states = self.states()
            if states != expected:
                raise RuntimeError(f'拒绝重复启动 Nav2，当前状态 {states}')
            self.log.info('Nav2 生命周期服务已响应，开始启动')
            # A missing response is ambiguous. Never resend STARTUP on a timeout.
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
            if self.call(self.manager, request, 90).success:
                self.log.info('Nav2 生命周期管理器已激活所有节点')
                return
            if attempt:
                break
            # Only recover an explicit failure at the very first configuration
            # step. Never reset an active, transitioning or partially activated stack.
            states = self.states()
            if states == dict(expected, controller_server=INACTIVE):
                self.log.warning('Nav2 首个节点配置后启动失败，清理未激活的控制器后重试一次')
                request = ChangeState.Request()
                request.transition.id = Transition.TRANSITION_CLEANUP
                if not self.call(self.cleanup, request, 10).success:
                    raise RuntimeError('未激活的 controller_server 清理失败')
            elif states == expected:
                self.log.warning('Nav2 尚未配置任何节点，重试一次')
            else:
                raise RuntimeError(f'Nav2 已部分启动，停止重试，当前状态 {states}')
        raise RuntimeError('Nav2 生命周期管理器启动失败，请检查节点日志')


def main():
    """Run only during launch. Shutdown must never trigger a new startup attempt."""
    rclpy.init()
    node = rclpy.create_node('g1_nav2_startup')
    try:
        Startup(node).start()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        if rclpy.ok():
            node.get_logger().error(f'Nav2 启动失败，{error}')
            return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
