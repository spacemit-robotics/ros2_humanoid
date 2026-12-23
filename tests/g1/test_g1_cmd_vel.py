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
import rclpy


def test_handover(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    asyncio.run(exercise(tmp_path))


async def exercise(tmp_path):
    topic = f"/test_bridge_{os.getpid()}/velocity"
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

    async def publish(value, duration, until=None):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            for ws in list(clients):
                await ws.send_json(dict(v=1, event="status", data=status))
            if value is not None:
                cmd = Twist()
                cmd.linear.x = value
                pub.publish(cmd)
            await asyncio.sleep(.03)
            if until and until():
                return
        assert until is None, requests

    process = await asyncio.create_subprocess_exec(
        os.environ["G1_CMD_VEL_EXECUTABLE"], "--ros-args", "-p", f"connection_file:={connection}",
        "-p", f"cmd_vel_topic:={topic}", "-p", "control_release_timeout_s:=5.0")
    try:
        await publish(0., 5, lambda: clients and pub.get_subscription_count() == 1 and requests)
        await publish(0., .4)
        assert requests == [("hello", {"token": "bridge-test", "name": "g1_ros_cmd_vel"})]
        moving = ("velocity", dict(vx=.1, vy=0., wz=0., valid_for_ms=300))
        await publish(.1, 2, lambda: moving in requests)
        assert requests[1] == ("acquire", {"revision": 1})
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
