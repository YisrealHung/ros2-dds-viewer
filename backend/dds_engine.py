"""
ros2-dds-viewer DDS Engine — Refactored from dds_client.py
Async-compatible DDS listener using CycloneDDS native C engine.
Messages are placed into an asyncio-safe queue for WebSocket broadcasting.

Supports:
  /scan, /map, /map_updates, /tf, /tf_static
  /global_costmap/costmap, /local_costmap/costmap (+ _raw variants)
  /local_costmap/footprint, /global_costmap/footprint, /footprint
  /local_costmap/published_footprint, /global_costmap/published_footprint
  /plan, /path, /received_global_plan
  /navigate_to_pose/_action/status
  /follow_waypoints/_action/status
  /navigate_through_poses/_action/status
  /amcl_pose
"""

import os
import sys
import time
import math
import threading
import asyncio
import base64
import numpy as np
from dataclasses import dataclass
from typing import Callable, Dict, Optional, List

from tf_tree import TFTree

# ── Path resolution ──────────────────────────────────────────────────────────
if getattr(sys, 'frozen', False):
    BASE_DIR = os.path.dirname(sys.executable)
else:
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))

def configure_dds(network_ip="auto", peer_ip="192.168.50.1"):
    XML_PATH = os.path.join(BASE_DIR, "dds_config.xml")
    
    if network_ip == "auto":
        interface_xml = "<NetworkInterfaceAddress>auto</NetworkInterfaceAddress>"
    else:
        interface_xml = f'<Interfaces><NetworkInterface address="{network_ip}"/></Interfaces>'

    with open(XML_PATH, "w", encoding="utf-8") as f:
        f.write(f"""<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      {interface_xml}
      <AllowMulticast>true</AllowMulticast>
    </General>
    <Discovery>
      <Peers>
        <Peer Address="{peer_ip}"/>
      </Peers>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>""")
    os.environ["CYCLONEDDS_URI"] = XML_PATH

import cyclonedds
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader
from cyclonedds.idl import IdlStruct
from cyclonedds.idl.types import sequence, array, float32, float64, uint32, int32, int8, uint8
from cyclonedds.qos import Qos, Policy

# ══════════════════════════════════════════════════════════════════════════════
# ROS 2 IDL Message Struct Definitions
# ══════════════════════════════════════════════════════════════════════════════

@dataclass
class Time(IdlStruct, typename='std_msgs::msg::dds_::Time_'):
    sec: int32
    nanosec: uint32

@dataclass
class Header(IdlStruct, typename='std_msgs::msg::dds_::Header_'):
    stamp: Time
    frame_id: str

@dataclass
class Vector3(IdlStruct, typename='geometry_msgs::msg::dds_::Vector3_'):
    x: float64
    y: float64
    z: float64

@dataclass
class Point32(IdlStruct, typename='geometry_msgs::msg::dds_::Point32_'):
    x: float32
    y: float32
    z: float32

@dataclass
class Polygon(IdlStruct, typename='geometry_msgs::msg::dds_::Polygon_'):
    points: sequence[Point32]

@dataclass
class PolygonStamped(IdlStruct, typename='geometry_msgs::msg::dds_::PolygonStamped_'):
    header: Header
    polygon: Polygon

@dataclass
class Quaternion(IdlStruct, typename='geometry_msgs::msg::dds_::Quaternion_'):
    x: float64
    y: float64
    z: float64
    w: float64

@dataclass
class Pose(IdlStruct, typename='geometry_msgs::msg::dds_::Pose_'):
    position: Vector3
    orientation: Quaternion

@dataclass
class PoseWithCovariance(IdlStruct, typename='geometry_msgs::msg::dds_::PoseWithCovariance_'):
    pose: Pose
    covariance: array[float64, 36]

@dataclass
class PoseWithCovarianceStamped(IdlStruct, typename='geometry_msgs::msg::dds_::PoseWithCovarianceStamped_'):
    header: Header
    pose: PoseWithCovariance

@dataclass
class PoseStamped(IdlStruct, typename='geometry_msgs::msg::dds_::PoseStamped_'):
    header: Header
    pose: Pose

@dataclass
class PathMsg(IdlStruct, typename='nav_msgs::msg::dds_::Path_'):
    header: Header
    poses: sequence[PoseStamped]

@dataclass
class UUIDMsg(IdlStruct, typename='unique_identifier_msgs::msg::dds_::UUID_'):
    uuid: array[uint8, 16]

@dataclass
class GoalInfo(IdlStruct, typename='action_msgs::msg::dds_::GoalInfo_'):
    goal_id: UUIDMsg
    stamp: Time

@dataclass
class GoalStatus(IdlStruct, typename='action_msgs::msg::dds_::GoalStatus_'):
    goal_info: GoalInfo
    status: int8

@dataclass
class GoalStatusArray(IdlStruct, typename='action_msgs::msg::dds_::GoalStatusArray_'):
    status_list: sequence[GoalStatus]

@dataclass
class Transform(IdlStruct, typename='geometry_msgs::msg::dds_::Transform_'):
    translation: Vector3
    rotation: Quaternion

@dataclass
class TransformStamped(IdlStruct, typename='geometry_msgs::msg::dds_::TransformStamped_'):
    header: Header
    child_frame_id: str
    transform: Transform

@dataclass
class TFMessage(IdlStruct, typename='tf2_msgs::msg::dds_::TFMessage_'):
    transforms: sequence[TransformStamped]

@dataclass
class LaserScanMsg(IdlStruct, typename='sensor_msgs::msg::dds_::LaserScan_'):
    header: Header
    angle_min: float32
    angle_max: float32
    angle_increment: float32
    time_increment: float32
    scan_time: float32
    range_min: float32
    range_max: float32
    ranges: sequence[float32]
    intensities: sequence[float32]

@dataclass
class MapMetaData(IdlStruct, typename='nav_msgs::msg::dds_::MapMetaData_'):
    map_load_time: Time
    resolution: float32
    width: uint32
    height: uint32
    origin: Pose

@dataclass
class OccupancyGridMsg(IdlStruct, typename='nav_msgs::msg::dds_::OccupancyGrid_'):
    header: Header
    info: MapMetaData
    data: sequence[int8]

@dataclass
class OccupancyGridUpdate(IdlStruct, typename='map_msgs::msg::dds_::OccupancyGridUpdate_'):
    header: Header
    x: int32
    y: int32
    width: uint32
    height: uint32
    data: sequence[int8]


# ══════════════════════════════════════════════════════════════════════════════
# Occupancy Grid → RGBA Numpy Array Conversion
# ══════════════════════════════════════════════════════════════════════════════

def occupancy_grid_to_rgba(grid_data: np.ndarray, layer_type: str) -> np.ndarray:
    """Convert occupancy grid to RGBA numpy array for WebSocket transmission."""
    gh, gw = grid_data.shape
    rgba = np.zeros((gh, gw, 4), dtype=np.uint8)

    if layer_type == "STATIC":
        unknown_mask = (grid_data < 0) | (grid_data == 255)
        free_mask = (grid_data == 0)
        wall_mask = (grid_data >= 50) & (~unknown_mask)
        cost_mask = (grid_data > 0) & (grid_data < 50)

        rgba[unknown_mask] = [30, 35, 48, 130]
        rgba[free_mask]    = [55, 65, 85, 170]
        rgba[wall_mask]    = [0, 220, 255, 240]
        rgba[cost_mask, 0] = 0
        rgba[cost_mask, 1] = 160
        rgba[cost_mask, 2] = 220
        rgba[cost_mask, 3] = 180

    elif layer_type in ("GLOBAL_COSTMAP", "LOCAL_COSTMAP"):
        lethal_mask = (grid_data >= 100)
        cost_mask = (grid_data > 0) & (~lethal_mask)

        if layer_type == "LOCAL_COSTMAP":
            rgba[lethal_mask] = [235, 80, 85, 140]
            if np.any(cost_mask):
                costs = grid_data[cost_mask].astype(np.float32) / 99.0
                rgba[cost_mask, 0] = np.clip(30 + costs * 200, 0, 255).astype(np.uint8)
                rgba[cost_mask, 1] = np.clip(180 - costs * 100, 0, 255).astype(np.uint8)
                rgba[cost_mask, 2] = np.clip(220 - costs * 110, 0, 255).astype(np.uint8)
                rgba[cost_mask, 3] = np.clip(25 + costs * 85, 0, 110).astype(np.uint8)
        else:
            rgba[lethal_mask] = [235, 80, 85, 115]
            if np.any(cost_mask):
                costs = grid_data[cost_mask].astype(np.float32) / 99.0
                rgba[cost_mask, 0] = np.clip(30 + costs * 200, 0, 255).astype(np.uint8)
                rgba[cost_mask, 1] = np.clip(180 - costs * 100, 0, 255).astype(np.uint8)
                rgba[cost_mask, 2] = np.clip(220 - costs * 110, 0, 255).astype(np.uint8)
                rgba[cost_mask, 3] = np.clip(15 + costs * 70, 0, 85).astype(np.uint8)

    return rgba


def rgba_to_base64_png(rgba: np.ndarray) -> str:
    """Convert RGBA numpy array to base64-encoded PNG string."""
    import io
    try:
        from PIL import Image
        gh, gw = rgba.shape[:2]
        img = Image.fromarray(rgba, 'RGBA')
        buf = io.BytesIO()
        img.save(buf, format='PNG', optimize=False)
        return base64.b64encode(buf.getvalue()).decode('ascii')
    except ImportError:
        # Fallback: send raw RGBA as base64 bytes
        return base64.b64encode(rgba.tobytes()).decode('ascii')


# ══════════════════════════════════════════════════════════════════════════════
# DDS Engine Thread
# ══════════════════════════════════════════════════════════════════════════════

class DDSEngine(threading.Thread):
    """
    DDS listener thread. Receives all ROS 2 topics via CycloneDDS,
    processes them, and posts serializable dicts into an asyncio Queue
    for the WebSocket server to broadcast.
    """

    def __init__(self, domain_id: int = 0, loop: asyncio.AbstractEventLoop = None):
        super().__init__(name="DDSEngine", daemon=True)
        self.domain_id = domain_id
        self.loop = loop                     # main asyncio event loop
        self.running = True
        self.tf_tree = TFTree()
        self.msg_queue: asyncio.Queue = None  # set after loop is known

        # Topic tracking for /tf frame updates
        self.active_topics: Dict[str, dict] = {}

        # Cached map data for incremental updates (/map_updates)
        self._static_map_data: Optional[np.ndarray] = None
        self._static_map_meta: Optional[dict] = None

    def set_queue(self, queue: asyncio.Queue):
        self.msg_queue = queue

    def _enqueue(self, msg: dict):
        """Thread-safe enqueue to asyncio Queue."""
        if self.loop and self.msg_queue:
            self.loop.call_soon_threadsafe(self.msg_queue.put_nowait, msg)

    def run(self):
        try:
            dp = DomainParticipant(self.domain_id)
            print(f"[DDSEngine] DomainParticipant created on Domain {self.domain_id}")

            # QoS profiles
            qos_be = Qos(Policy.Reliability.BestEffort, Policy.Durability.Volatile)
            qos_map = Qos(
                Policy.Reliability.Reliable(max_blocking_time=10_000_000),
                Policy.Durability.TransientLocal,
                Policy.History.KeepLast(1)
            )
            qos_rel = Qos(
                Policy.Reliability.Reliable(max_blocking_time=10_000_000),
                Policy.Durability.Volatile
            )

            # Create all readers
            readers = self._create_readers(dp, qos_be, qos_map, qos_rel)
            print(f"[DDSEngine] Listening on {len(readers)} DDS readers...")

            while self.running:
                for topic_name, reader, msg_type in readers:
                    try:
                        for sample in reader.take():
                            self._process(topic_name, msg_type, sample)
                    except Exception:
                        pass
                time.sleep(0.002)

        except Exception as e:
            print(f"[DDSEngine Error] {e}")
            import traceback; traceback.print_exc()

    def _create_readers(self, dp, qos_be, qos_map, qos_rel):
        def R(topic_name_dds, msg_cls, qos):
            t = Topic(dp, topic_name_dds, msg_cls)
            return DataReader(dp, t, qos=qos)

        scan_r = R('rt/scan', LaserScanMsg, qos_be)

        map_r1 = R('rt/map', OccupancyGridMsg, qos_map)
        map_r2 = R('rt/map', OccupancyGridMsg, qos_be)
        map_r3 = R('rt/map', OccupancyGridMsg, qos_rel)

        mupd_r1 = R('rt/map_updates', OccupancyGridUpdate, qos_be)
        mupd_r2 = R('rt/map_updates', OccupancyGridUpdate, qos_map)

        gcost_r1 = R('rt/global_costmap/costmap',     OccupancyGridMsg, qos_map)
        gcost_r2 = R('rt/global_costmap/costmap_raw', OccupancyGridMsg, qos_map)
        lcost_r1 = R('rt/local_costmap/costmap',      OccupancyGridMsg, qos_map)
        lcost_r2 = R('rt/local_costmap/costmap_raw',  OccupancyGridMsg, qos_map)

        fp_r1 = R('rt/local_costmap/footprint',           PolygonStamped, qos_be)
        fp_r2 = R('rt/global_costmap/footprint',          PolygonStamped, qos_be)
        fp_r3 = R('rt/footprint',                         PolygonStamped, qos_be)
        fp_r4 = R('rt/local_costmap/published_footprint', PolygonStamped, qos_be)
        fp_r5 = R('rt/global_costmap/published_footprint',PolygonStamped, qos_be)

        path_r1 = R('rt/plan',                PathMsg, qos_be)
        path_r2 = R('rt/path',                PathMsg, qos_be)
        path_r3 = R('rt/received_global_plan',PathMsg, qos_be)

        status_r1 = R('rt/navigate_to_pose/_action/status',     GoalStatusArray, qos_be)
        status_r2 = R('rt/follow_waypoints/_action/status',     GoalStatusArray, qos_be)
        status_r3 = R('rt/navigate_through_poses/_action/status',GoalStatusArray,qos_be)

        amcl_r = R('rt/amcl_pose', PoseWithCovarianceStamped, qos_be)

        tf_r  = R('rt/tf',        TFMessage, qos_rel)
        tfs_r = R('rt/tf_static', TFMessage, qos_map)

        return [
            ("/scan",         scan_r,    "LaserScan"),
            ("/map",          map_r1,    "OccupancyGrid"),
            ("/map",          map_r2,    "OccupancyGrid"),
            ("/map",          map_r3,    "OccupancyGrid"),
            ("/map_updates",  mupd_r1,   "OccupancyGridUpdate"),
            ("/map_updates",  mupd_r2,   "OccupancyGridUpdate"),
            ("/global_costmap/costmap",     gcost_r1, "OccupancyGrid"),
            ("/global_costmap/costmap_raw", gcost_r2, "OccupancyGrid"),
            ("/local_costmap/costmap",      lcost_r1, "OccupancyGrid"),
            ("/local_costmap/costmap_raw",  lcost_r2, "OccupancyGrid"),
            ("/local_costmap/footprint",            fp_r1, "PolygonStamped"),
            ("/global_costmap/footprint",           fp_r2, "PolygonStamped"),
            ("/footprint",                          fp_r3, "PolygonStamped"),
            ("/local_costmap/published_footprint",  fp_r4, "PolygonStamped"),
            ("/global_costmap/published_footprint", fp_r5, "PolygonStamped"),
            ("/plan",                path_r1, "Path"),
            ("/path",                path_r2, "Path"),
            ("/received_global_plan",path_r3, "Path"),
            ("/navigate_to_pose/_action/status",      status_r1, "GoalStatusArray"),
            ("/follow_waypoints/_action/status",      status_r2, "GoalStatusArray"),
            ("/navigate_through_poses/_action/status",status_r3, "GoalStatusArray"),
            ("/amcl_pose", amcl_r, "PoseWithCovarianceStamped"),
            ("/tf",        tf_r,   "TFMessage"),
            ("/tf_static", tfs_r,  "TFMessage"),
        ]

    def _process(self, topic: str, msg_type: str, sample):
        now = time.time()

        # ── TF ──────────────────────────────────────────────────────────────
        if topic in ("/tf", "/tf_static"):
            frames = {}
            for ts in sample.transforms:
                pf = ts.header.frame_id
                cf = ts.child_frame_id
                t  = ts.transform.translation
                r  = ts.transform.rotation
                self.tf_tree.update_transform(pf, cf, (t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
                # Compute yaw for 2D display
                siny_cosp = 2.0 * (r.w * r.z + r.x * r.y)
                cosy_cosp = 1.0 - 2.0 * (r.y * r.y + r.z * r.z)
                yaw = math.atan2(siny_cosp, cosy_cosp)
                frames[cf] = {
                    "parent": pf,
                    "tx": float(t.x), "ty": float(t.y), "tz": float(t.z),
                    "rx": float(r.x), "ry": float(r.y), "rz": float(r.z), "rw": float(r.w),
                    "yaw": float(yaw)
                }
            if frames:
                self._enqueue({"type": "tf", "frames": frames})
            return

        # ── AMCL Pose ───────────────────────────────────────────────────────
        if topic == "/amcl_pose":
            pos = sample.pose.pose.position
            ori = sample.pose.pose.orientation
            siny_cosp = 2.0 * (ori.w * ori.z + ori.x * ori.y)
            cosy_cosp = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            self._enqueue({
                "type": "amcl_pose",
                "x": float(pos.x), "y": float(pos.y), "yaw": float(yaw),
                "frame_id": sample.header.frame_id
            })
            return

        # ── LaserScan ────────────────────────────────────────────────────────
        if topic == "/scan":
            ranges = np.array(sample.ranges, dtype=np.float32)
            rmin, rmax = sample.range_min, sample.range_max
            amin, ainc = sample.angle_min, sample.angle_increment
            angles = amin + np.arange(len(ranges), dtype=np.float32) * ainc
            valid = (ranges >= rmin) & (ranges <= rmax) & np.isfinite(ranges)
            vr, va = ranges[valid], angles[valid]
            xs = (vr * np.cos(va)).astype(np.float16)
            ys = (vr * np.sin(va)).astype(np.float16)
            pts = np.column_stack((xs, ys))
            self._enqueue({
                "type": "scan",
                "frame_id": sample.header.frame_id,
                "points": pts.tolist()
            })
            return

        # ── Footprint ────────────────────────────────────────────────────────
        if msg_type == "PolygonStamped":
            pts = []
            if hasattr(sample, "polygon") and hasattr(sample.polygon, "points"):
                for p in sample.polygon.points:
                    pts.append([float(p.x), float(p.y)])
            frame = sample.header.frame_id if hasattr(sample, "header") else "base_link"
            self._enqueue({
                "type": "footprint",
                "frame_id": frame,
                "points": pts
            })
            return

        # ── Nav Path ─────────────────────────────────────────────────────────
        if msg_type == "Path":
            pts = [[float(p.pose.position.x), float(p.pose.position.y)] for p in sample.poses]
            self._enqueue({
                "type": "path",
                "frame_id": sample.header.frame_id,
                "points": pts
            })
            return

        # ── Goal Status ───────────────────────────────────────────────────────
        if msg_type == "GoalStatusArray":
            if sample.status_list:
                latest = sample.status_list[-1]
                code = int(latest.status)
                STATUS_MAP = {1:"ACCEPTED", 2:"EXECUTING", 3:"CANCELING",
                              4:"SUCCEEDED", 5:"ABORTED", 6:"CANCELED"}
                self._enqueue({
                    "type": "nav_status",
                    "action": topic,
                    "status_code": code,
                    "status_str": STATUS_MAP.get(code, f"UNKNOWN({code})")
                })
            return

        # ── OccupancyGridUpdate (incremental SLAM map patches) ───────────────
        if msg_type == "OccupancyGridUpdate":
            if self._static_map_data is None:
                return
            try:
                ux, uy = int(sample.x), int(sample.y)
                uw, uh = int(sample.width), int(sample.height)
                raw = np.array(sample.data, dtype=np.int8)
                if len(raw) == uw * uh:
                    patch = raw.reshape((uh, uw))
                    gh, gw = self._static_map_data.shape
                    if uy + uh <= gh and ux + uw <= gw:
                        self._static_map_data[uy:uy+uh, ux:ux+uw] = patch
                        rgba = occupancy_grid_to_rgba(self._static_map_data, "STATIC")
                        self._enqueue({
                            "type": "map",
                            "layer": "static",
                            **self._static_map_meta,
                            "data_b64": rgba_to_base64_png(rgba),
                            "raw_width": int(gw),
                            "raw_height": int(gh)
                        })
            except Exception:
                pass
            return

        # ── OccupancyGrid ─────────────────────────────────────────────────────
        if msg_type == "OccupancyGrid":
            w, h = int(sample.info.width), int(sample.info.height)
            res = float(sample.info.resolution)
            pos = sample.info.origin.position
            ori = sample.info.origin.orientation
            # Compute yaw from origin quaternion
            siny_cosp = 2.0 * (ori.w * ori.z + ori.x * ori.y)
            cosy_cosp = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
            origin_yaw = float(math.atan2(siny_cosp, cosy_cosp))

            raw = np.array(sample.data, dtype=np.int8)
            grid = raw.reshape((h, w)) if len(raw) == w * h else np.zeros((h, w), dtype=np.int8)

            # Determine layer type
            if topic == "/map":
                layer = "static"
                layer_type = "STATIC"
                self._static_map_data = grid.copy()
                self._static_map_meta = {
                    "resolution": res, "width": w, "height": h,
                    "origin_x": float(pos.x), "origin_y": float(pos.y),
                    "origin_yaw": origin_yaw,
                    "frame_id": sample.header.frame_id,
                    "raw_width": w, "raw_height": h
                }
            elif "global" in topic:
                layer = "global_costmap"
                layer_type = "GLOBAL_COSTMAP"
            else:
                layer = "local_costmap"
                layer_type = "LOCAL_COSTMAP"

            rgba = occupancy_grid_to_rgba(grid, layer_type)
            self._enqueue({
                "type": "map",
                "layer": layer,
                "resolution": res,
                "width": w, "height": h,
                "origin_x": float(pos.x),
                "origin_y": float(pos.y),
                "origin_yaw": origin_yaw,
                "frame_id": sample.header.frame_id,
                "raw_width": w, "raw_height": h,
                "data_b64": rgba_to_base64_png(rgba)
            })
            return

    def stop(self):
        self.running = False
