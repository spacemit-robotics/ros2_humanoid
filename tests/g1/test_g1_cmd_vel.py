# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Exercise the ROS bridge against a loopback operator, never a robot."""

import asyncio
import json
import os
import signal
import time

from aiohttp import web
from geometry_msgs.msg import Twist
import pytest
import rclpy
from std_msgs.msg import String


@pytest.mark.parametrize("scenario", [
    "handover", "single_zero", "invalid_input", "silent_resume", "in_place_turn", "default_turn",
])
def test_handover(tmp_path, monkeypatch, scenario):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    asyncio.run(exercise(tmp_path, scenario))


async def exercise(tmp_path, scenario):
    namespace = f"/test_bridge_{os.getpid()}_{scenario}"
    topic = f"{namespace}/velocity"
    access = dict(revision=1, voice="chat", navigation_paused=False, returning=False)
    status = dict(
        online=True, hmi_connected=True, zero_ready=True, state="RL", policy="walk",
        age_ms=0, rl_hz=50, velocity=dict(vx=0, vy=0, wz=0), owner="",
        owns_control=False, lease_remaining_ms=0, automation=access,
        fault=dict(active=False, latched=False, sequence=0, source="", code="", detail=""),
        interaction=dict(phase="IDLE", action="", progress=0),
        request=dict(sequence=0, operation="", phase="", message=""),
    )
    requests = []
    clients = set()

    async def handle(request):
        ws = web.WebSocketResponse()
        await ws.prepare(request)
        clients.add(ws)
        try:
            async for packet in ws:
                message = packet.json()
                op, args = message["op"], message["args"]
                requests.append((op, args))
                data = {}
                if op == "hello":
                    data = dict(catalog=dict(robot="g1", policies=[]), status=status)
                elif op in ("acquire", "release"):
                    status.update(owns_control=op == "acquire", owner="bridge" if op == "acquire" else "")
                    access["revision"] += 1
                await ws.send_json(dict(v=1, id=message["id"], ok=True, code="ok", message="", data=data))
        finally:
            clients.discard(ws)
        return ws

    app = web.Application()
    app.router.add_get("/api/v1/ws", handle)
    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", 0)
    await site.start()
    endpoint = f"ws://127.0.0.1:{runner.addresses[0][1]}"
    connection = tmp_path / "connection.json"
    connection.write_text(json.dumps(dict(endpoint=endpoint, navigation_token="bridge-test", token="wrong-role")))
    rclpy.init()
    node = rclpy.create_node("cmd_vel_authority_test")
    pub = node.create_publisher(Twist, topic, 1)
    reports = []
    node.create_subscription(String, f"{namespace}/g1_cmd_vel_bridge/status", lambda m: reports.append(m.data), 1)

    def send(value, vy=0., wz=0.):
        cmd = Twist()
        cmd.linear.x = value
        cmd.linear.y = vy
        cmd.angular.z = wz
        pub.publish(cmd)

    async def publish(value, duration, until=None, *, send_status=True, vy=0., wz=0.):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if send_status:
                for ws in list(clients):
                    await ws.send_json(dict(v=1, event="status", data=status))
            if value is not None:
                send(value, vy, wz)
            rclpy.spin_once(node, timeout_sec=0.)
            await asyncio.sleep(.03)
            if until and until():
                return
        assert until is None, (requests, reports[-3:])

    rate = 5.0 if scenario == "single_zero" else 10.0
    turn_args = []
    if scenario == "in_place_turn":
        turn_args = ["-p", "min_angular_velocity:=0.0", "-p", "min_in_place_angular_velocity:=0.3"]
    process = await asyncio.create_subprocess_exec(
        os.environ["G1_CMD_VEL_EXECUTABLE"], "--ros-args", "-p", f"connection_file:={connection}",
        "-r", f"__ns:={namespace}", "-p", f"cmd_vel_topic:={topic}", "-p", "control_release_timeout_s:=5.0",
        "-p", f"publish_rate_hz:={rate}", *turn_args)
    try:
        await publish(0., 5, lambda: clients and pub.get_subscription_count() == 1 and requests)
        await publish(0., .4)
        assert requests == [("hello", {"token": "bridge-test", "name": "g1_ros_cmd_vel"})]
        if scenario in ("in_place_turn", "default_turn"):
            steering = .08 if scenario == "in_place_turn" else .3
            for vx, vy, wz, expected in [
                (0., 0., .06, .3), (0., 0., -.1, -.3), (0., 0., .6, .6),
                (.5, 0., .08, steering), (0., .1, -.08, -steering), (.5, 0., 0., 0.),
            ]:
                requests.clear()
                target = ("velocity", dict(vx=vx, vy=vy, wz=expected, valid_for_ms=300))
                await publish(vx, 2, lambda: target in requests, vy=vy, wz=wz)
            requests.clear()
            await publish(0., 2, lambda: ("release", {}) in requests)
            assert ("velocity", dict(vx=0., vy=0., wz=0., valid_for_ms=300)) in requests
            return
        moving = ("velocity", dict(vx=.1, vy=0., wz=0., valid_for_ms=300))
        if scenario == "silent_resume":
            access.update(navigation_paused=True, revision=2)
            await publish(None, 2, lambda: reports and "blocked=true" in reports[-1])
            await publish(.1, .3)
            access.update(navigation_paused=False, revision=3)
            await publish(.1, .3)
            send(float("nan"))
            await asyncio.sleep(.03)
            await publish(.1, .4)
            assert "blocked=true" in reports[-1]
            await publish(None, 2, lambda: "blocked=false" in reports[-1])
            assert len(requests) == 1  # Silence clears the block without acquiring control.
            await publish(.1, 2, lambda: moving in requests)
            return

        if scenario == "invalid_input":
            for value in (float("nan"), float("inf")):
                requests.clear()
                send(value)
                await asyncio.sleep(.03)
                await publish(.1, 2, lambda: moving in requests)
                assert all(args["vx"] == .1 for op, args in requests if op == "velocity")
                await publish(0., .4)
            return

        await publish(.1, 2, lambda: moving in requests)
        assert requests[1] == ("acquire", {"revision": 1})
        if scenario == "single_zero":
            # Start just after a velocity RPC, then deliver both samples in one 200 ms timer period.
            requests.clear()
            send(0.)
            await asyncio.sleep(.03)
            await publish(.1, 2, lambda: requests and requests[-1][0] == "release")
            # The release succeeded but the last status still shows us as owner for one tick.
            await publish(.1, .32, send_status=False)
            assert [op for op, _ in requests] == ["velocity", "release"]
            assert "forwarding=false" in reports[-1]
            await publish(.1, 2, lambda: moving in requests)
            sequence = [(op, args.get("vx")) for op, args in requests if op != "renew"]
            assert sequence[:4] == [("velocity", 0.), ("release", None), ("acquire", None), ("velocity", .1)]
            return

        await publish(0., .6)
        assert requests[-1][0] == "release"
        access.update(voice="armed", revision=4)
        await publish(0., .2)
        requests.clear()
        await publish(.1, .5)
        access.update(voice="chat", navigation_paused=True, revision=5)
        await publish(.1, .5)
        access.update(navigation_paused=False, revision=6)
        await publish(.1, .5)
        assert not requests  # A held input cannot restart after human takeover.
        await publish(0., .3)
        await publish(.1, 2, lambda: moving in requests)
        await publish(None, .8)
        assert requests[-1][0] == "release"
        access.update(voice="offline", revision=9)
        requests.clear()
        await publish(.1, 2, lambda: moving in requests)
        await publish(None, .8)
        assert status["owns_control"] and ("renew", {}) in requests
        assert [args["vx"] for op, args in requests if op == "velocity"][-1] == 0.
        await publish(0., .4)
        assert requests[-1][0] == "release"
    finally:
        if process.returncode is None:
            process.send_signal(signal.SIGINT)
            try:
                await asyncio.wait_for(process.wait(), 2)
            except asyncio.TimeoutError:
                process.kill()
                await process.wait()
        node.destroy_node()
        rclpy.shutdown()
        await runner.cleanup()
