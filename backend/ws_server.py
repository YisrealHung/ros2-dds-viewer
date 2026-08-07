"""
ros2-dds-viewer WebSocket Server
Manages bidirectional communication between DDS Engine and Web Frontend.

- Broadcasts DDS messages to all connected frontend clients
- Receives commands from frontend and routes to DDSPublisher
- Heartbeat ping/pong to detect stale connections
- Auto-reconnect-friendly (stateless sessions)
"""

import asyncio
import json
import time
import traceback
from typing import Set, Optional

try:
    import websockets
    from websockets.server import WebSocketServerProtocol
except ImportError:
    raise ImportError("Please install websockets: pip install websockets")


class WebSocketServer:
    """
    Async WebSocket server.
    Bridges DDS Engine (via asyncio.Queue) ↔ Web Frontend clients.
    """

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 9090,
        dds_publisher=None,
        dds_engine=None,
        init_callback=None,
        network_ips=None,
    ):
        self.host = host
        self.port = port
        self.publisher = dds_publisher
        self.engine = dds_engine
        self.init_callback = init_callback
        self.network_ips = network_ips or ["auto"]
        self.clients: Set[WebSocketServerProtocol] = set()
        self.msg_queue: asyncio.Queue = asyncio.Queue(maxsize=512)

        # Throttle maps: topic → last_send_time
        self._throttle: dict = {}
        self._throttle_intervals = {
            "scan":          0.05,   # 20 Hz max
            "tf":            0.05,   # 20 Hz max
            "footprint":     0.1,    # 10 Hz
            "map":           0.0,    # always send (infrequent)
            "path":          0.0,
            "nav_status":    0.0,
            "amcl_pose":     0.2,
        }

    async def start(self):
        """Start the WebSocket server and the broadcast dispatcher."""
        # Inject the queue into the DDS engine
        if self.engine:
            self.engine.set_queue(self.msg_queue)

        dispatcher = asyncio.create_task(self._dispatch_loop())

        print(f"[WSServer] Listening on ws://{self.host}:{self.port}")
        async with websockets.serve(
            self._on_client_connect,
            self.host,
            self.port,
            ping_interval=20,
            ping_timeout=10,
            max_size=None,
        ):
            await asyncio.gather(dispatcher, asyncio.Future())  # run forever

    # ── Client lifecycle ──────────────────────────────────────────────────────

    async def _on_client_connect(self, ws: WebSocketServerProtocol):
        self.clients.add(ws)
        remote = ws.remote_address
        print(f"[WSServer] Client connected: {remote}  (total={len(self.clients)})")

        if self.engine is None:
            # Send initialization request
            await self._send_one(ws, {
                "type": "init_request", 
                "ips": self.network_ips,
                "server": "ros2-dds-viewer Backend"
            })
        else:
            # Send a welcome/state message
            await self._send_one(ws, {"type": "connected", "server": "ros2-dds-viewer Backend"})

        # Replay TF frames if available
        if self.engine and self.engine.tf_tree:
            frames = self._build_tf_snapshot()
            if frames:
                await self._send_one(ws, {"type": "tf", "frames": frames})

        try:
            async for raw in ws:
                await self._handle_command(ws, raw)
        except websockets.exceptions.ConnectionClosedError:
            pass
        except Exception as e:
            print(f"[WSServer] Client error: {e}")
        finally:
            self.clients.discard(ws)
            print(f"[WSServer] Client disconnected: {remote}  (total={len(self.clients)})")

    def _build_tf_snapshot(self) -> dict:
        """Snapshot current TF tree for new clients."""
        tf = self.engine.tf_tree
        result = {}
        with tf.lock:
            for child, (parent, mat, _) in tf.transforms.items():
                tx, ty, tz = float(mat[0,3]), float(mat[1,3]), float(mat[2,3])
                import math
                # Extract yaw from rotation matrix
                yaw = math.atan2(float(mat[1,0]), float(mat[0,0]))
                result[child] = {
                    "parent": parent,
                    "tx": tx, "ty": ty, "tz": tz,
                    "yaw": yaw
                }
        return result

    # ── Inbound command routing ───────────────────────────────────────────────

    async def _handle_command(self, ws: WebSocketServerProtocol, raw: str):
        try:
            cmd = json.loads(raw)
        except json.JSONDecodeError:
            print(f"[WSServer] Invalid JSON from client: {raw[:100]}")
            return

        action = cmd.get("cmd", "")
        
        # Intercept init_dds command
        if action == "init_dds" and self.engine is None and self.init_callback is not None:
            ip = cmd.get("ip", "auto")
            peer = cmd.get("peer", "192.168.50.1")
            print(f"[WSServer] Received init_dds: IP={ip}, Peer={peer}")
            # Call the init callback which returns (engine, publisher)
            self.engine, self.publisher = self.init_callback(ip, peer)
            if self.engine:
                self.engine.set_queue(self.msg_queue)
                self.engine.start()
                # Broadcast that we are now connected
                for client in list(self.clients):
                    await self._send_one(client, {"type": "connected", "server": "ros2-dds-viewer Backend"})
            return

        pub = self.publisher
        
        # Block other commands if not initialized
        if self.engine is None or pub is None:
            return

        try:
            if action == "publish_initial_pose" and pub:
                pub.publish_initial_pose(
                    float(cmd["x"]), float(cmd["y"]), float(cmd["yaw"]),
                    frame_id=cmd.get("frame_id", "map")
                )
                await self._broadcast({"type": "cmd_ack", "cmd": action, "ok": True})

            elif action == "publish_goal_pose" and pub:
                pub.publish_goal_pose(
                    float(cmd["x"]), float(cmd["y"]), float(cmd["yaw"]),
                    frame_id=cmd.get("frame_id", "map")
                )
                await self._broadcast({"type": "cmd_ack", "cmd": action, "ok": True})

            elif action == "follow_waypoints" and pub:
                pub.publish_follow_waypoints(
                    cmd["waypoints"],
                    frame_id=cmd.get("frame_id", "map")
                )
                await self._broadcast({"type": "cmd_ack", "cmd": action, "ok": True})

            elif action == "nav_through_poses" and pub:
                pub.publish_nav_through_poses(
                    cmd["waypoints"],
                    frame_id=cmd.get("frame_id", "map")
                )
                await self._broadcast({"type": "cmd_ack", "cmd": action, "ok": True})

            elif action == "cancel_navigation" and pub:
                pub.cancel_all_navigation_goals()
                await self._broadcast({"type": "cmd_ack", "cmd": action, "ok": True})

            elif action == "cmd_vel" and pub:
                pub.publish_cmd_vel(
                    float(cmd.get("linear_x", 0.0)),
                    float(cmd.get("angular_z", 0.0)),
                    float(cmd.get("linear_y", 0.0))
                )

            elif action == "stop_cmd_vel" and pub:
                pub.publish_cmd_vel(0.0, 0.0)

            elif action == "get_tf_frames":
                frames = self._build_tf_snapshot()
                await self._send_one(ws, {"type": "tf", "frames": frames})

            elif action == "ping":
                await self._send_one(ws, {"type": "pong", "ts": time.time()})

            else:
                print(f"[WSServer] Unknown command: {action}")

        except Exception as e:
            print(f"[WSServer] Command error ({action}): {e}")
            traceback.print_exc()
            await self._send_one(ws, {"type": "cmd_ack", "cmd": action, "ok": False, "error": str(e)})

    # ── Outbound broadcast dispatcher ─────────────────────────────────────────

    async def _dispatch_loop(self):
        """Drain the DDS message queue and broadcast to all connected clients."""
        while True:
            try:
                msg = await asyncio.wait_for(self.msg_queue.get(), timeout=1.0)
                msg_type = msg.get("type", "")

                # Throttle check
                interval = self._throttle_intervals.get(msg_type, 0.0)
                if interval > 0:
                    last = self._throttle.get(msg_type, 0.0)
                    now = time.monotonic()
                    if now - last < interval:
                        self.msg_queue.task_done()
                        continue
                    self._throttle[msg_type] = now

                await self._broadcast(msg)
                self.msg_queue.task_done()

            except asyncio.TimeoutError:
                continue
            except Exception as e:
                print(f"[WSServer] Dispatch error: {e}")

    async def _broadcast(self, msg: dict):
        if not self.clients:
            return
        try:
            text = json.dumps(msg, ensure_ascii=False)
        except Exception as e:
            print(f"[WSServer] JSON serialize error: {e}")
            return

        dead = set()
        for ws in self.clients.copy():
            try:
                await ws.send(text)
            except websockets.exceptions.ConnectionClosed:
                dead.add(ws)
            except Exception:
                dead.add(ws)

        self.clients -= dead

    async def _send_one(self, ws: WebSocketServerProtocol, msg: dict):
        try:
            await ws.send(json.dumps(msg, ensure_ascii=False))
        except Exception:
            pass
