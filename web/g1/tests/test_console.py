# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Exercise the real web binary against localhost-only, synthetic ROS publishers."""

import json
import os
from pathlib import Path
import runpy
import shutil
import signal
import socket
import sqlite3
import struct
import subprocess
import tempfile
import threading
import time
from unittest.mock import patch
import urllib.error
import urllib.request
import zlib

from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from launch import LaunchContext
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as Plan
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster
import yaml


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

    def __init__(self, node, manual=False):
        self.manual = manual
        self.status = 'state=RL online=true owner= blocked=false forwarding=false'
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
        self.algorithm = node.create_publisher(String, '/g1/localization/status', 1)
        self.reset = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.bridge = node.create_publisher(String, '/g1_cmd_vel_bridge/status', 1)
        self.polygon = node.create_publisher(
            PolygonStamped, '/local_costmap/published_footprint', 1)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial.append, 1)
        node.create_timer(.1, self.publish)
        if manual:
            self.commands = []
            node.create_subscription(Twist, '/g1_web/teleop_cmd_vel',
                                     self.commands.append, qos_profile_sensor_data)
            return
        self.server = ActionServer(
            node, NavigateToPose, '/navigate_to_pose', execute_callback=self.execute,
            cancel_callback=lambda request: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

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
        if not self.manual:
            m.data = [max(0, 100 - min(i % 140, 139 - i % 140, i // 140, 119 - i // 140) * 10)
                      for i in range(16800)]
            self.cost.publish(m)
        m.header.frame_id = 'odom'
        if not self.manual:
            m.data = [int(max(0, 100 - 8 * ((i % 140 - 92)**2 + (i // 140 - 65)**2)**.5))
                      for i in range(16800)]
            self.local.publish(m)
        cloud = PointCloud2(header=m.header, width=4, height=1, point_step=12, row_step=48)
        cloud.fields = [PointField(name=k, offset=4*i, datatype=7, count=1)
                        for i, k in enumerate('xyz')]
        cloud.data = struct.pack('<12f', 1.1, .25, 1., 1.1, .25, .8, .8, .3, 0., 1., .2, 1.)
        self.cloud.publish(cloud)
        if self.status:
            self.bridge.publish(String(data=self.status))
        info = Info(loop_closure_id=5 if self.match else 0)
        info.header.stamp = stamp
        self.info.publish(info)
        self.algorithm.publish(String(data='orb' if self.match else 'sift'))
        if self.manual:
            return
        footprint = PolygonStamped(header=m.header)
        footprint.polygon.points = [Point32(x=x, y=y) for x, y in
                                    [(.45, -.25), (.45, .25), (.75, .25), (.75, -.25)]]
        self.polygon.publish(footprint)
        path = Plan()
        path.header.frame_id = 'map'
        for x, y in [(1.2, 0.), (1., .5), (0., 1.4), (-2., 1.8)]:
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y = x, y
            path.poses.append(p)
        self.plan.publish(path)


def check_manual(api, mock, working):
    wait_for(lambda: api().get('canDrive'))
    state = api()
    assert state['mode'] == 'manual' and working.startswith('manual_')
    assert not state['canInit'] and not state['canGoal'] and not state['nav']
    assert state['robot'] and state['odom'] and state['footprint'] is None
    assert set(state['layers']) == {'cloud', 'map'}
    pose = dict(x=-1., y=1., yaw=1.)
    api('goal', pose, 409)
    api('initial', pose, 409)
    arm = dict(working=working, speed=dict(linear=.4, angular=.7), direction='left')
    api('arm', dict(arm, working='stale'), 409)
    api('arm', dict(arm, speed='fast'), 409)
    for linear, angular in [(.09, .7), (.71, .7), (.4, .29), (.4, 1.01),
                            (None, .7), (.4, True), ('0.4', .7)]:
        api('arm', dict(arm, speed=dict(linear=linear, angular=angular)), 409)
    api('arm', dict(arm, direction='invalid'), 409)
    api('drive', dict(working=working, lease='unknown'), 409)
    assert not mock.commands

    def moving(command):
        return (command.linear.x, command.linear.y, command.angular.z)

    def press(direction, linear=.4, angular=.7):
        speed = dict(linear=linear, angular=angular)
        token = api('arm', dict(arm, direction=direction, speed=speed))
        req = dict(token, working=working)
        before = len(mock.commands)
        api('drive', req)
        wait_for(lambda: len(mock.commands) > before)
        return req

    def stopped():
        wait_for(lambda: moving(mock.commands[-1]) == (0., 0., 0.), seconds=2)

    for direction, velocity in [('left', (0., .4, 0.)), ('right', (0., -.4, 0.)),
                                ('forward', (.4, 0., 0.)), ('back', (-.4, 0., 0.)),
                                ('turnLeft', (0., 0., .7)), ('turnRight', (0., 0., -.7))]:
        req = press(direction)
        assert moving(mock.commands[-1]) == velocity
        api('halt', req)
        stopped()
        api('drive', req, 409)
    for direction, velocity in [('forward', (.7, 0., 0.)), ('turnRight', (0., 0., -1.))]:
        req = press(direction, linear=.7, angular=1.)
        assert moving(mock.commands[-1]) == velocity
        api('halt', req)
        stopped()
    req = press('right', linear=.1)
    assert moving(mock.commands[-1]) == (0., -.1, 0.)
    api('arm', arm, 409)
    api('save', dict(working=working, name='in_motion'), 409)
    stopped()  # No more heartbeats, even if the browser never sends a release.
    api('drive', req, 409)
    req = press('turnLeft', angular=.3)
    assert moving(mock.commands[-1]) == (0., 0., .3)
    api('halt', {})
    stopped()
    api('drive', req, 409)
    ready = mock.status
    mock.status = 'state=RL online=true owner=tui blocked=false forwarding=false'
    wait_for(lambda: not api()['canDrive'])
    api('arm', arm, 409)
    mock.status = ready
    wait_for(lambda: api()['canDrive'])
    req = press('left')
    mock.status = 'state=RL online=true owner= blocked=true forwarding=false'
    stopped()
    mock.status = ready
    wait_for(lambda: api()['canDrive'])
    api('drive', req, 409)
    api('save', dict(working=working, name='手动建图'))
    req = press('forward')
    api('stop', {})
    stopped()
    api('drive', req, 409)
    assert not mock.initial and not mock.goals


@pytest.mark.parametrize('manual', [False, True])
def test_console(manual):
    executable = os.environ['G1_WEB_EXECUTABLE']
    assets = Path(__file__).resolve().parents[1] / 'static'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = str(120 + (os.getpid() + int(manual)) % 80)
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
                with urllib.request.urlopen(req, timeout=8) as response:
                    result = response.read()
                    assert response.status == code
                    if op.startswith('layer/') or op == 'preview':
                        return result
                    return json.loads(result)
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
            assert api()['controller'] == 'rpp'
            api('start', dict(mode='localization', controller='unknown'), 409)
            api('start', dict(mode='manual', controller='omni'), 409)
            assert not (root / 'controller').exists()
            if not manual:
                api('start', dict(mode='unsupported'), 409)
                api('start', dict(mode='localization', selected='old'), 409)
                api('start', {})
                wait_for(lambda: api()['stack'] == 'active')
                assert api()['mode'] == 'localization'
                assert (root / 'controller').read_text().strip() == 'rpp'
                api('map', dict(action='archive', name='g1_rgbd_map'), 409)
                api('save', dict(name='invalid'), 409)
                api('start', {}, 409)
                api('stop', {})
                wait_for(lambda: api()['stack'] == 'inactive')
                api('map', dict(action='backup', name='g1_rgbd_map', dest='../test'), 409)
                api('map', dict(action='archive', name='g1_rgbd_map'))
                assert (root / 'trash/g1_rgbd_map.db').is_file()
                assert not api()['selected'] and 'preview' not in api()['layers']
                api('start', dict(mode='localization'), 409)
                api('map', dict(action='restore', name='g1_rgbd_map'))
                assert (root.parent / 'g1_rgbd_map.db').is_file()
                api('map', dict(action='backup', name='g1_rgbd_map', dest='测试'))
                api('map', dict(action='rename', name='测试', dest='copy'))
                api('map', dict(action='archive', name='copy'))
                assert api('maps', {})['files'][1]['trash']
                assert not api('maps', {})['files'][0]['dictionary']
                api('map', dict(action='restore', name='copy'))
                api('map', dict(action='select', name='copy'))
                assert api()['selected'] == 'copy'
                rev = api('maps', {})['files'][1]['revision']
                api('map', dict(action='purge', name='copy', revision=rev), 409)
                api('map', dict(action='archive', name='copy'))
                assert not api()['selected']
                deleted = root / 'trash/copy.db'
                assert deleted.is_file() and not (root / 'maps/copy.db').exists()
                api('map', dict(action='backup', name='g1_rgbd_map', dest='copy'), 409)
                api('map', dict(action='purge', name='copy', revision=rev), 409)
                assert deleted.is_file()
                rev = api('maps', {})['files'][1]['revision']
                api('map', dict(action='purge', name='copy', revision=rev))
                assert not deleted.exists()
                api('map', dict(action='purge', name='copy', revision=rev), 409)
                assert len(api('logs', {})) == 2
                api('clear', {})
                assert len(api('logs', {})) == 1
            start = dict(mode='manual') if manual else dict(mode='mapping', controller='omni')
            api('start', start)
            wait_for(lambda: api()['stack'] == 'active')
            working = api()['working']
            if not manual:
                assert api()['mode'] == 'mapping' and working.startswith('slam_')
                assert api()['controller'] == 'omni'
                assert (root / 'controller').read_text().strip() == 'omni'
                api('start', dict(controller='rpp'), 409)
                assert (root / 'controller').read_text().strip() == 'omni'
                speed = dict(linear=.4, angular=.7)
                api('arm', dict(working=working, speed=speed, direction='left'), 409)
            else:
                assert not (root / 'controller').exists()
            assert (root / 'mapping').read_text().strip() == working
            db = root / 'maps' / (working + '.db')
            setup_database(db)
            api('save', dict(name='no_grid'), 409)
            api('map', dict(action='backup', name=working, dest='invalid'), 409)
            rclpy.init()
            node = rclpy.create_node('web_test_robot' if manual else 'controller_server')
            if not manual:
                node.declare_parameter(
                    'FollowPath.plugin',
                    'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
            mock = MockRobot(node, manual)

            def backup(request, response):
                shutil.copyfile(db, str(db) + '.back')
                return response

            node.create_service(Empty, '/rtabmap/backup', backup)
            executor = MultiThreadedExecutor(num_threads=3)
            executor.add_node(node)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            if manual:
                check_manual(api, mock, working)
                assert (root / 'maps/手动建图.db').is_file()
                return
            wait_for(lambda: api().get('activeController') == 'rpp' and api()['tracking'])
            assert not api()['canGoal']
            api('goal', dict(x=-1., y=1., yaw=1.), 409)
            assert not mock.goals
            node.set_parameters([rclpy.parameter.Parameter(
                'FollowPath.plugin', value='humanoid::G1OmniController')])
            wait_for(lambda: api().get('canGoal'))
            assert api()['activeController'] == 'omni'
            assert api()['tracking'] and not api()['matched'] and not api()['canInit']
            assert not api()['localizationAlgorithm']
            pose = dict(x=-1., y=1., yaw=1.)
            api('initial', pose, 409)
            api('save', dict(name='快照', working='stale'), 409)
            api('save', dict(name='快照', working=working))
            api('save', dict(name='快照'), 409)
            assert api('preview', dict(name='快照')).startswith(b'\x89PNG')
            with sqlite3.connect(root / 'maps/快照.db') as saved:
                grid = saved.execute('SELECT opt_map FROM Admin').fetchone()[0]
                assert struct.unpack('<iii', grid[-12:]) == (120, 140, 1)
                assert len(zlib.decompress(grid[:-12])) == 16800
            api('goal', pose)
            wait_for(lambda: api()['busy'])
            api('save', dict(name='busy'), 409)
            api('cancel', {})
            wait_for(lambda: not api()['busy'])
            api('stop', {})
            wait_for(lambda: api()['stack'] == 'inactive')
            assert db.is_file()
            wait_for(lambda: api().get('canInit') and api().get('cloud'))
            assert api()['live'] and not api()['canGoal']
            assert api()['localizationAlgorithm'] == 'sift'
            api('goal', pose, 409)
            api('initial', pose)
            wait_for(lambda: mock.initial)
            assert mock.initial[0].header.frame_id == 'map'
            assert mock.initial[0].pose.covariance[0] == .25
            mock.match = True
            wait_for(lambda: api()['canGoal'] and api()['localizationAlgorithm'] == 'orb')
            # RViz and other /initialpose publishers invalidate the previous fix too.
            mock.match = False
            wait_for(lambda: api()['localizationAlgorithm'] == 'sift')
            reset = PoseWithCovarianceStamped()
            reset.header.frame_id = 'map'
            reset.header.stamp = node.get_clock().now().to_msg()
            mock.reset.publish(reset)
            wait_for(lambda: not api()['matched'])
            late = Info(loop_closure_id=5)
            late.header.stamp = mock.initial[0].header.stamp
            mock.info.publish(late)
            api('goal', pose, 409)
            assert not api()['canGoal']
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


@pytest.mark.parametrize('controller', ['rpp', 'omni'])
def test_mapping_planner(tmp_path, monkeypatch, controller):
    """Check both installed profiles and keep incremental SLAM in known space."""
    package = Path(__file__).resolve().parents[3]
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))
    lookup = 'ament_index_python.packages.get_package_share_directory'
    installed = tmp_path / 'share/humanoid'
    installed.mkdir(parents=True)
    (installed / 'config').symlink_to(package / 'config/g1')
    with patch(lookup, return_value=str(installed)):
        launch = runpy.run_path(str(package / 'launch/g1/g1_rgbd_nav2.launch.py'))
        *arguments, include, starter = launch['generate_launch_description']().entities
    assert dict(include.launch_arguments)['autostart'] == 'false'
    assert starter.node_executable == 'g1_nav2_startup.py'
    context = LaunchContext()
    if controller == 'omni':
        context.launch_configurations['controller'] = controller
    for argument in arguments:
        argument.execute(context)
    params = dict(include.launch_arguments)['params_file']
    suffix = 'omni' if controller == 'omni' else 'params'
    original = installed / 'config' / f'g1_rgbd_nav2_{suffix}.yaml'
    assert params.perform(context) == str(original)
    expected = yaml.safe_load(original.read_text())
    config = expected['controller_server']['ros__parameters']
    assert not config['use_sim_time']
    smoother = expected['velocity_smoother']['ros__parameters']
    if controller == 'omni':
        assert config['FollowPath']['plugin'] == 'humanoid::G1OmniController'
        follow = config['FollowPath']
        assert [follow['cruise_speed'], follow['lateral_speed'], follow['max_yaw_rate']] == [
            .45, .22, .65]
        assert smoother['max_velocity'] == [.45, .22, .65]
        assert smoother['min_velocity'] == [-follow['strafe_drift_speed'], -.22, -.65]
    else:
        assert config['FollowPath']['plugin'].endswith('::RegulatedPurePursuitController')
        assert smoother['max_velocity'][1] == smoother['min_velocity'][1] == 0.
    context.launch_configurations['mapping'] = 'true'
    rewritten = Path(params.perform(context))
    expected['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    assert yaml.safe_load(rewritten.read_text()) == expected


@pytest.mark.parametrize('mapping,controller', [
    ('', None), ('', 'omni'), ('slam', 'omni'), ('slam', 'rpp'), ('manual', 'omni'),
    ('', 'invalid')])
def test_navigation_script(tmp_path, mapping, controller):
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
    if mapping:
        name = mapping + '_20261230_120000'
        (root / 'mapping').write_text(name + '\n')
        database = root / 'maps' / (name + '.db')
    else:
        (root / 'selected').write_text('copy\n')
        database = root / 'maps/copy.db'
        database.write_bytes(b'stub')
    for name in ['ros2', 'start_odom.sh']:
        command = tmp_path / name
        command.write_text('#!/bin/bash\necho "$0 $*" >> "$HOME/commands"\nexec /bin/sleep 8\n')
        command.chmod(0o700)
    env = {'PATH': str(tmp_path), 'HOME': str(tmp_path),
           'FASTRTPS_DEFAULT_PROFILES_FILE': str(profile)}
    if controller:
        (root / 'controller').write_text(controller + '\n')
    if controller == 'invalid':
        bad = subprocess.run(['/bin/bash', str(script)], env=env, timeout=3)
        assert bad.returncode != 0 and not (tmp_path / 'commands').exists()
        return
    proc = subprocess.Popen(['/bin/bash', str(script)], start_new_session=True, env=env)
    try:
        log = tmp_path / 'commands'
        count = 4 if mapping == 'manual' else 5
        wait_for(lambda: log.exists() and len(log.read_text().splitlines()) == count, seconds=4)
        lines = log.read_text()
        assert 'g1_cmd_vel_bridge.launch.py' in lines and 'control_release_timeout_s:=20' in lines
        assert 'g1_fact_tf.launch.py' in lines and 'start_odom.sh' in lines
        if mapping:
            assert 'g1_rgbd_slam.launch.py database_path:=' + str(database) in lines
            assert 'localization:=' not in lines
            if mapping == 'manual':
                assert 'cmd_vel_topic:=/g1_web/teleop_cmd_vel' in lines
                assert 'g1_rgbd_nav2.launch.py' not in lines
            else:
                assert 'g1_rgbd_nav2.launch.py mapping:=true' in lines
        else:
            prefix = 'g1_rgbd_slam.launch.py localization:=true database_path:='
            assert prefix + str(database) in lines
            assert 'mapping:=true' not in lines
        if mapping != 'manual':
            assert 'g1_rgbd_nav2.launch.py' in lines
            assert 'controller:=' + (controller or 'rpp') in lines
            assert 'cmd_vel_topic:=' not in lines
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGTERM)
        proc.wait(timeout=5)
    if mapping:
        database.write_bytes(b'keep')
        retry = subprocess.run(['/bin/bash', str(script)], env=env, timeout=3)
        assert retry.returncode != 0 and database.read_bytes() == b'keep'
        assert log.read_text() == lines
