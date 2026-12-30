# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Exercise the real web binary against localhost-only, synthetic ROS publishers."""

import json
import os
from pathlib import Path
import signal
import socket
import sqlite3
import struct
import subprocess
import tempfile
import threading
import time
import urllib.error
import urllib.request
import zlib

from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as Plan
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster


def wait_for(test, seconds=10):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            value = test()
            if value:
                return value
        except urllib.error.URLError:
            pass
        time.sleep(.1)
    raise AssertionError('Timed out waiting for ' + str(test))


def setup_database(path):
    with sqlite3.connect(path) as db:
        db.executescript('''
            CREATE TABLE Admin(opt_map BLOB,opt_map_x_min,opt_map_y_min,opt_map_resolution);
            CREATE TABLE Node(id INTEGER);
            CREATE TABLE Word(id INTEGER);
            INSERT INTO Node VALUES (1);
        ''')
        blob = zlib.compress(bytes(100)) + struct.pack('<iii', 10, 10, 1)
        db.execute('INSERT INTO Admin VALUES(?, -1, -1, 0.2)', (blob,))


class MockRobot:
    """Never publish velocity or connect to a real navigation server."""

    def __init__(self, node):
        self.node = node
        self.initial = []
        self.goals = []
        self.stop = False
        self.active = True
        self.match = False
        self.broadcaster = TransformBroadcaster(node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid = node.create_publisher(OccupancyGrid, '/map', latched)
        self.local = node.create_publisher(OccupancyGrid, '/local_costmap/costmap', latched)
        self.cost = node.create_publisher(OccupancyGrid, '/global_costmap/costmap', latched)
        self.patch = node.create_publisher(
            OccupancyGridUpdate, '/global_costmap/costmap_updates', 10)
        self.cloud = node.create_publisher(PointCloud2, '/camera/obstacles', 1)
        self.plan = node.create_publisher(Plan, '/plan', 1)
        self.info = node.create_publisher(Info, '/info', 1)
        self.bridge = node.create_publisher(String, '/g1_cmd_vel_bridge/status', 1)
        self.polygon = node.create_publisher(
            PolygonStamped, '/local_costmap/published_footprint', 1)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial.append, 1)
        self.server = ActionServer(
            node, NavigateToPose, '/navigate_to_pose', execute_callback=self.execute,
            cancel_callback=lambda request: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        node.create_timer(.1, self.publish)

    def execute(self, handle):
        self.goals.append(handle.request.pose)
        while not self.stop and not handle.is_cancel_requested:
            handle.publish_feedback(NavigateToPose.Feedback(distance_remaining=1.5))
            time.sleep(.1)
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return NavigateToPose.Result()

    def publish(self):
        if not self.active:
            return
        stamp = self.node.get_clock().now().to_msg()
        for frame, child in [('map', 'odom'), ('odom', 'base_footprint')]:
            tf = TransformStamped(child_frame_id=child)
            tf.header.frame_id, tf.header.stamp = frame, stamp
            tf.transform.translation.x = 0.6
            tf.transform.rotation.w = 1.
            self.broadcaster.sendTransform(tf)
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = stamp
        m.info.width, m.info.height, m.info.resolution = 140, 120, .05
        m.info.origin.position.x, m.info.origin.position.y = -3.5, -3.
        m.info.origin.orientation.w = 1.
        m.data = [100 if i % 140 in (0, 139) or i // 140 in (0, 119) else 0
                  for i in range(16800)]
        self.grid.publish(m)
        m.data = [max(0, 100 - min(i % 140, 139 - i % 140, i // 140, 119 - i // 140) * 10)
                  for i in range(16800)]
        self.cost.publish(m)
        m.header.frame_id = 'odom'
        m.data = [int(max(0, 100 - 8 * ((i % 140 - 92)**2 + (i // 140 - 65)**2)**.5))
                  for i in range(16800)]
        self.local.publish(m)
        cloud = PointCloud2(header=m.header, width=4, height=1, point_step=12, row_step=48)
        cloud.fields = [PointField(name=k, offset=4*i, datatype=7, count=1)
                        for i, k in enumerate('xyz')]
        cloud.data = struct.pack('<12f', 1.1, .25, 1., 1.1, .25, .8, .8, .3, 0., 1., .2, 1.)
        self.cloud.publish(cloud)
        footprint = PolygonStamped(header=m.header)
        footprint.polygon.points = [Point32(x=x, y=y) for x, y in
                                    [(.45, -.25), (.45, .25), (.75, .25), (.75, -.25)]]
        self.polygon.publish(footprint)
        self.bridge.publish(String(data='state=RL online=true owner= blocked=false'))
        self.info.publish(Info(loop_closure_id=5 if self.match else 0))
        path = Plan()
        path.header.frame_id = 'map'
        for x, y in [(1.2, 0.), (1., .5), (0., 1.4), (-2., 1.8)]:
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y = x, y
            path.poses.append(p)
        self.plan.publish(path)


def test_console():
    executable = os.environ['G1_WEB_EXECUTABLE']
    assets = Path(__file__).resolve().parents[1] / 'static'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = str(120 + os.getpid() % 80)
    with tempfile.TemporaryDirectory() as home, socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = str(sock.getsockname()[1])
        sock.close()
        root = Path(home) / '.ros/g1_web'
        root.mkdir(parents=True)
        setup_database(root.parent / 'g1_rgbd_map.db')
        (root / 'logs').mkdir()
        (root / 'logs/navigation-0.jsonl').write_text(' ' * (512 * 1024))
        # The PATH below contains only a test double. Never contact the host's system manager.
        stub = Path(home) / 'systemctl'
        stub.write_text('''#!/bin/sh
case "$2" in
    show) if [ -s "$HOME/active" ]; then echo active; else echo inactive; fi ;;
    start) echo active > "$HOME/active" ;;
    stop) : > "$HOME/active" ;;
    *) exit 1 ;;
esac
''')
        stub.chmod(0o700)
        process = subprocess.Popen([executable], env={
            **os.environ, 'PATH': home, 'G1_WEB_MANAGED': '1',
            'HOME': home, 'G1_WEB_STATIC': str(assets), 'G1_WEB_PORT': port})
        url = 'http://127.0.0.1:' + port + '/api/'

        def api(op='state', body=None, code=200):
            req = urllib.request.Request(url + op, headers={
                'Content-Type': 'application/json'},
                data=None if body is None else json.dumps(body).encode())
            try:
                with urllib.request.urlopen(req, timeout=3) as response:
                    result = response.read()
                    assert response.status == code
                    return result if op.startswith('layer/') else json.loads(result)
            except urllib.error.HTTPError as error:
                assert error.code == code, error.read()

        def layer(name):
            rev = api()['layers'][name]['rev']
            return api('layer/' + name + '?v=' + str(rev))

        executor = None
        try:
            wait_for(lambda: api().get('layers', {}).get('preview'))
            assert layer('preview').startswith(b'\x89PNG')
            assert not (root / 'key').exists()
            assert api('maps', {})['selected'] == 'g1_rgbd_map'
            assert api('logs', {})
            wait_for(lambda: api()['stack'] == 'inactive')
            api('start', {})
            wait_for(lambda: api()['stack'] == 'active')
            api('start', {}, 409)
            api('stop', {})
            wait_for(lambda: api()['stack'] == 'inactive')
            api('map', dict(action='backup', name='g1_rgbd_map', dest='../test'), 409)
            api('map', dict(action='archive', name='g1_rgbd_map'), 409)
            api('map', dict(action='backup', name='g1_rgbd_map', dest='测试'))
            api('map', dict(action='rename', name='测试', dest='copy'))
            api('map', dict(action='archive', name='copy'))
            assert api('maps', {})['files'][1]['trash']
            assert not api('maps', {})['files'][0]['dictionary']
            api('map', dict(action='restore', name='copy'))
            api('map', dict(action='select', name='copy'))
            assert api()['selected'] == 'copy'
            assert len(api('logs', {})) == 2
            api('clear', {})
            assert len(api('logs', {})) == 1
            rclpy.init()
            node = rclpy.create_node('web_test_robot')
            mock = MockRobot(node)
            executor = MultiThreadedExecutor(num_threads=3)
            executor.add_node(node)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            wait_for(lambda: api().get('canInit') and api().get('cloud'))
            assert api()['live'] and not api()['canGoal']
            pose = dict(x=-1., y=1., yaw=1.)
            api('goal', pose, 409)
            api('initial', pose)
            wait_for(lambda: mock.initial)
            assert mock.initial[0].header.frame_id == 'map'
            assert mock.initial[0].pose.covariance[0] == .25
            mock.match = True
            wait_for(lambda: api()['canGoal'])
            assert api()['robot'] == [1.2, 0., 0.]
            assert api()['odom'] == [.6, 0., 0.]
            assert api()['footprint']['frame'] == 'odom'
            for grid in ['map', 'global', 'local']:
                assert layer(grid).startswith(b'\x89PNG')
            assert len(layer('cloud')) == 8
            assert len(json.loads(layer('path'))) == 4
            api('map', dict(action='select', name='g1_rgbd_map'), 409)
            api('goal', dict(pose, x=99.), 409)
            api('goal', pose)
            wait_for(lambda: api()['task'].get('remaining') == 1.5)
            api('goal', pose, 409)
            api('initial', pose, 409)
            assert mock.goals[0].pose.position.x == -1.
            api('cancel', {})
            wait_for(lambda: api()['task']['state'] == 'canceled')
            mock.active = False
            wait_for(lambda: not api()['cloud'] and api()['robot'] is None)
            assert not api()['canGoal'] and 'cloud' not in api()['layers']
            rev = api()['layers']['global']['rev']
            previous = layer('global')
            patch = OccupancyGridUpdate(width=1, height=1, x=50, y=45, data=[90])
            patch.header.frame_id = 'map'
            mock.patch.publish(patch)
            wait_for(lambda: api()['layers'].get('global', {}).get('rev', rev) != rev)
            assert api('layer/global?v=' + str(rev)) == previous
            assert layer('global') != previous
        finally:
            if executor:
                mock.stop = True
                executor.shutdown()
                node.destroy_node()
                rclpy.shutdown()
                thread.join(timeout=3)
            process.send_signal(signal.SIGINT)
            process.wait(timeout=10)
            assert process.returncode == 0


def test_navigation_script(tmp_path):
    """Check the supervised launch command lines using only stand-ins."""
    script = Path(__file__).resolve().parents[1] / 'systemd/navigation.sh'
    prefix = tmp_path / 'spacemit_robot/output/staging'
    prefix.mkdir(parents=True)
    (prefix / 'setup.bash').write_text('true')
    (tmp_path / 'g1_navigation_connection.json').write_text('{}')
    profile = tmp_path / 'profile.xml'
    profile.write_text('<profiles/>')
    root = tmp_path / '.ros/g1_web'
    (root / 'maps').mkdir(parents=True)
    (root / 'selected').write_text('copy\n')
    database = root / 'maps/copy.db'
    database.write_bytes(b'stub')
    for name in ['ros2', 'start_odom.sh']:
        command = tmp_path / name
        command.write_text('#!/bin/bash\necho "$0 $*" >> "$HOME/commands"\nexec /bin/sleep 8\n')
        command.chmod(0o700)
    proc = subprocess.Popen(
        ['/bin/bash', str(script)], start_new_session=True,
        env={'PATH': str(tmp_path), 'HOME': str(tmp_path),
             'FASTRTPS_DEFAULT_PROFILES_FILE': str(profile)})
    try:
        log = tmp_path / 'commands'
        wait_for(lambda: log.exists() and len(log.read_text().splitlines()) == 5, seconds=4)
        lines = log.read_text()
        assert 'g1_cmd_vel_bridge.launch.py' in lines and 'control_release_timeout_s:=20' in lines
        assert 'g1_fact_tf.launch.py' in lines and 'start_odom.sh' in lines
        assert 'g1_rgbd_slam.launch.py localization:=true database_path:=' + str(database) in lines
        assert 'g1_rgbd_nav2.launch.py' in lines
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5)
