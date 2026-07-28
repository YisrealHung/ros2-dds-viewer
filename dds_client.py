"""
Standalone DDS Communication Engine for Windows ROS 2 Viewer.
Uses Eclipse CycloneDDS Native C Engine over LAN.
Supports:
1. Fast-DDS protocol matching with physical robots.
2. /scan, /map, /global_costmap/costmap, /local_costmap/costmap
3. /local_costmap/footprint, /global_costmap/footprint, /footprint (geometry_msgs/msg/PolygonStamped)
4. Nav2 Path & Global Plan (/plan, /path, /received_global_plan)
5. Nav2 Action Goal Status (/navigate_to_pose/_action/status for Succeeded / Aborted detection)
6. /tf (RELIABLE QoS for AMCL map->odom transforms) and /tf_static (TRANSIENT_LOCAL QoS).
7. High-performance silent TF tree background processing (zero UI thread callback flooding).
"""

import os
import sys
import time
import math
import threading
import numpy as np
from dataclasses import dataclass
from typing import Callable, Dict, Optional

from tf_tree import TFTree

if getattr(sys, 'frozen', False):
    BASE_DIR = os.path.dirname(sys.executable)
else:
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))

XML_PATH = os.path.join(BASE_DIR, "dds_config.xml")
if not os.path.exists(XML_PATH):
    with open(XML_PATH, "w", encoding="utf-8") as f:
        f.write("""<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <NetworkInterfaceAddress>192.168.50.218</NetworkInterfaceAddress>
      <AllowMulticast>true</AllowMulticast>
    </General>
    <Discovery>
      <Peers>
        <Peer Address="192.168.50.1"/>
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

# ================= ROS 2 IDL Message Struct Definitions =================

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



class DDSListenerThread(threading.Thread):
    def __init__(self, domain_id: int = 0, callback: Optional[Callable] = None):
        super().__init__()
        self.domain_id = domain_id
        self.callback = callback
        self.running = True
        self.daemon = True
        self.active_topics: Dict[str, dict] = {}
        self.tf_tree = TFTree()

    def run(self):
        try:
            dp = DomainParticipant(self.domain_id)
            print(f"[CycloneDDS Client] Native C DomainParticipant created on Domain {self.domain_id}")

            qos_scan = Qos(
                Policy.Reliability.BestEffort,
                Policy.Durability.Volatile
            )

            qos_map = Qos(
                Policy.Reliability.Reliable(max_blocking_time=10000000),
                Policy.Durability.TransientLocal,
                Policy.History.KeepLast(1)
            )

            qos_tf = Qos(
                Policy.Reliability.Reliable(max_blocking_time=10000000),
                Policy.Durability.Volatile
            )

            qos_rel_vol = Qos(
                Policy.Reliability.Reliable(max_blocking_time=10000000),
                Policy.Durability.Volatile
            )

            # Topics
            topic_scan = Topic(dp, 'rt/scan', LaserScanMsg)
            reader_scan = DataReader(dp, topic_scan, qos=qos_scan)

            topic_map = Topic(dp, 'rt/map', OccupancyGridMsg)
            reader_map_transient = DataReader(dp, topic_map, qos=qos_map)
            reader_map_volatile = DataReader(dp, topic_map, qos=qos_scan)
            reader_map_rel_vol = DataReader(dp, topic_map, qos=qos_rel_vol)

            topic_map_updates = Topic(dp, 'rt/map_updates', OccupancyGridUpdate)
            reader_map_updates1 = DataReader(dp, topic_map_updates, qos=qos_scan)
            reader_map_updates2 = DataReader(dp, topic_map_updates, qos=qos_map)
            reader_map_updates3 = DataReader(dp, topic_map_updates, qos=qos_rel_vol)

            topic_gcost1 = Topic(dp, 'rt/global_costmap/costmap', OccupancyGridMsg)
            reader_gcost1 = DataReader(dp, topic_gcost1, qos=qos_map)

            topic_gcost2 = Topic(dp, 'rt/global_costmap/costmap_raw', OccupancyGridMsg)
            reader_gcost2 = DataReader(dp, topic_gcost2, qos=qos_map)

            topic_lcost1 = Topic(dp, 'rt/local_costmap/costmap', OccupancyGridMsg)
            reader_lcost1 = DataReader(dp, topic_lcost1, qos=qos_map)

            topic_lcost2 = Topic(dp, 'rt/local_costmap/costmap_raw', OccupancyGridMsg)
            reader_lcost2 = DataReader(dp, topic_lcost2, qos=qos_map)

            # Footprint Topics
            topic_footprint1 = Topic(dp, 'rt/local_costmap/footprint', PolygonStamped)
            reader_footprint1 = DataReader(dp, topic_footprint1, qos=qos_scan)

            topic_footprint2 = Topic(dp, 'rt/global_costmap/footprint', PolygonStamped)
            reader_footprint2 = DataReader(dp, topic_footprint2, qos=qos_scan)

            topic_footprint3 = Topic(dp, 'rt/footprint', PolygonStamped)
            reader_footprint3 = DataReader(dp, topic_footprint3, qos=qos_scan)

            topic_footprint4 = Topic(dp, 'rt/local_costmap/published_footprint', PolygonStamped)
            reader_footprint4 = DataReader(dp, topic_footprint4, qos=qos_scan)

            topic_footprint5 = Topic(dp, 'rt/global_costmap/published_footprint', PolygonStamped)
            reader_footprint5 = DataReader(dp, topic_footprint5, qos=qos_scan)

            # Nav2 Path Topics
            topic_plan1 = Topic(dp, 'rt/plan', PathMsg)
            reader_plan1 = DataReader(dp, topic_plan1, qos=qos_scan)

            topic_plan2 = Topic(dp, 'rt/path', PathMsg)
            reader_plan2 = DataReader(dp, topic_plan2, qos=qos_scan)

            topic_plan3 = Topic(dp, 'rt/received_global_plan', PathMsg)
            reader_plan3 = DataReader(dp, topic_plan3, qos=qos_scan)

            # Nav2 Action Goal Status
            topic_status = Topic(dp, 'rt/navigate_to_pose/_action/status', GoalStatusArray)
            reader_status = DataReader(dp, topic_status, qos=qos_scan)

            topic_status_fw = Topic(dp, 'rt/follow_waypoints/_action/status', GoalStatusArray)
            reader_status_fw = DataReader(dp, topic_status_fw, qos=qos_scan)

            topic_status_tp = Topic(dp, 'rt/navigate_through_poses/_action/status', GoalStatusArray)
            reader_status_tp = DataReader(dp, topic_status_tp, qos=qos_scan)

            topic_amcl = Topic(dp, 'rt/amcl_pose', PoseWithCovarianceStamped)
            reader_amcl = DataReader(dp, topic_amcl, qos=qos_scan)

            topic_tf = Topic(dp, 'rt/tf', TFMessage)
            reader_tf = DataReader(dp, topic_tf, qos=qos_tf)

            topic_tf_static = Topic(dp, 'rt/tf_static', TFMessage)
            reader_tf_static = DataReader(dp, topic_tf_static, qos=qos_map)

            readers = [
                ("/scan", reader_scan, "sensor_msgs/msg/LaserScan"),
                ("/map", reader_map_transient, "nav_msgs/msg/OccupancyGrid"),
                ("/map", reader_map_volatile, "nav_msgs/msg/OccupancyGrid"),
                ("/map", reader_map_rel_vol, "nav_msgs/msg/OccupancyGrid"),
                ("/map_updates", reader_map_updates1, "map_msgs/msg/OccupancyGridUpdate"),
                ("/map_updates", reader_map_updates2, "map_msgs/msg/OccupancyGridUpdate"),
                ("/map_updates", reader_map_updates3, "map_msgs/msg/OccupancyGridUpdate"),
                ("/amcl_pose", reader_amcl, "geometry_msgs/msg/PoseWithCovarianceStamped"),
                ("/global_costmap/costmap", reader_gcost1, "nav_msgs/msg/OccupancyGrid"),
                ("/global_costmap/costmap_raw", reader_gcost2, "nav_msgs/msg/OccupancyGrid"),
                ("/local_costmap/costmap", reader_lcost1, "nav_msgs/msg/OccupancyGrid"),
                ("/local_costmap/costmap_raw", reader_lcost2, "nav_msgs/msg/OccupancyGrid"),
                ("/local_costmap/footprint", reader_footprint1, "geometry_msgs/msg/PolygonStamped"),
                ("/global_costmap/footprint", reader_footprint2, "geometry_msgs/msg/PolygonStamped"),
                ("/footprint", reader_footprint3, "geometry_msgs/msg/PolygonStamped"),
                ("/local_costmap/published_footprint", reader_footprint4, "geometry_msgs/msg/PolygonStamped"),
                ("/global_costmap/published_footprint", reader_footprint5, "geometry_msgs/msg/PolygonStamped"),
                ("/plan", reader_plan1, "nav_msgs/msg/Path"),
                ("/path", reader_plan2, "nav_msgs/msg/Path"),
                ("/received_global_plan", reader_plan3, "nav_msgs/msg/Path"),
                ("/navigate_to_pose/_action/status", reader_status, "action_msgs/msg/GoalStatusArray"),
                ("/follow_waypoints/_action/status", reader_status_fw, "action_msgs/msg/GoalStatusArray"),
                ("/navigate_through_poses/_action/status", reader_status_tp, "action_msgs/msg/GoalStatusArray"),
                ("/tf", reader_tf, "tf2_msgs/msg/TFMessage"),
                ("/tf_static", reader_tf_static, "tf2_msgs/msg/TFMessage")
            ]

            print(f"[CycloneDDS Client] Listening for physical robot topics (/scan, /map, /local_costmap/footprint, /plan, /path, /tf)...")

            while self.running:
                for topic_name, reader, msg_type in readers:
                    try:
                        for sample in reader.take():
                            self.process_sample(topic_name, msg_type, sample)
                    except Exception:
                        pass
                time.sleep(0.002)

        except Exception as e:
            print(f"[CycloneDDS Error] {e}")

    def process_sample(self, topic_name: str, msg_type: str, sample):
        now = time.time()
        parsed_msg = None

        if topic_name in ("/tf", "/tf_static"):
            for ts in sample.transforms:
                p_frame = ts.header.frame_id
                c_frame = ts.child_frame_id
                trans = (ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z)
                rot = (ts.transform.rotation.x, ts.transform.rotation.y, ts.transform.rotation.z, ts.transform.rotation.w)
                self.tf_tree.update_transform(p_frame, c_frame, trans, rot)
            
            if topic_name not in self.active_topics:
                print(f"[DDS Client] Discovered Physical Robot Topic: {topic_name}!")
                self.active_topics[topic_name] = {"type": msg_type, "count": 0, "last_seen": now, "hz": 0.0}
            tinfo = self.active_topics[topic_name]
            tinfo["count"] += 1
            dt = now - tinfo["last_seen"]
            if dt > 0:
                tinfo["hz"] = 0.9 * tinfo["hz"] + 0.1 * (1.0 / dt) if tinfo["hz"] > 0 else 1.0 / dt
            tinfo["last_seen"] = now
            return

        elif topic_name == "/amcl_pose":
            pos = sample.pose.pose.position
            ori = sample.pose.pose.orientation
            # Convert quaternion to yaw angle
            siny_cosp = 2.0 * (ori.w * ori.z + ori.x * ori.y)
            cosy_cosp = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            parsed_msg = {
                "type": msg_type,
                "x": float(pos.x),
                "y": float(pos.y),
                "yaw": float(yaw),
                "frame_id": sample.header.frame_id
            }

        elif topic_name == "/navigate_to_pose/_action/status":
            if sample.status_list and len(sample.status_list) > 0:
                latest = sample.status_list[-1]
                code = int(latest.status)
                status_map = {
                    1: "ACCEPTED",
                    2: "EXECUTING",
                    3: "CANCELING",
                    4: "SUCCEEDED",
                    5: "ABORTED",
                    6: "CANCELED"
                }
                status_str = status_map.get(code, f"UNKNOWN({code})")
                parsed_msg = {
                    "type": msg_type,
                    "status_code": code,
                    "status_str": status_str
                }

        elif topic_name == "/scan":
            ranges = np.array(sample.ranges, dtype=np.float32)
            rmin, rmax = sample.range_min, sample.range_max
            amin, ainc = sample.angle_min, sample.angle_increment
            angles = amin + np.arange(len(ranges), dtype=np.float32) * ainc

            valid_mask = (ranges >= rmin) & (ranges <= rmax) & np.isfinite(ranges)
            vranges = ranges[valid_mask]
            vangles = angles[valid_mask]

            xs = vranges * np.cos(vangles)
            ys = vranges * np.sin(vangles)
            zs = np.zeros_like(xs)
            pts_3d = np.column_stack((xs, ys, zs))

            parsed_msg = {
                "type": msg_type,
                "header": {"frame_id": sample.header.frame_id},
                "points_3d": pts_3d
            }

        elif "PolygonStamped" in msg_type or "Polygon" in msg_type:
            f_pts = []
            if hasattr(sample, "polygon") and hasattr(sample.polygon, "points"):
                for pt in sample.polygon.points:
                    f_pts.append([pt.x, pt.y, getattr(pt, 'z', 0.0)])
            
            frame_id = sample.header.frame_id if hasattr(sample, "header") else "base_link"
            parsed_msg = {
                "type": msg_type,
                "header": {"frame_id": frame_id},
                "points_3d": np.array(f_pts, dtype=np.float32) if len(f_pts) > 0 else np.array([], dtype=np.float32)
            }

        elif "Path" in msg_type:
            path_pts = []
            for p in sample.poses:
                path_pts.append([p.pose.position.x, p.pose.position.y, p.pose.position.z])
            
            parsed_msg = {
                "type": msg_type,
                "header": {"frame_id": sample.header.frame_id},
                "points_3d": np.array(path_pts, dtype=np.float32) if len(path_pts) > 0 else np.array([], dtype=np.float32)
            }

        elif "OccupancyGridUpdate" in msg_type:
            raw_data = np.array(sample.data, dtype=np.int8)
            frame_id = getattr(sample.header, 'frame_id', 'map') if hasattr(sample, 'header') else 'map'
            parsed_msg = {
                "type": msg_type,
                "header": {"frame_id": frame_id},
                "x": int(sample.x),
                "y": int(sample.y),
                "width": int(sample.width),
                "height": int(sample.height),
                "data": raw_data
            }

        elif "OccupancyGrid" in msg_type:
            w, h = sample.info.width, sample.info.height
            res = sample.info.resolution
            pos = sample.info.origin.position
            ori = sample.info.origin.orientation

            raw_data = np.array(sample.data, dtype=np.int8)
            grid_2d = raw_data.reshape((h, w)) if len(raw_data) == w * h else np.zeros((h, w), dtype=np.int8)

            parsed_msg = {
                "type": msg_type,
                "header": {"frame_id": sample.header.frame_id},
                "resolution": res,
                "width": w,
                "height": h,
                "origin": {
                    "position": (pos.x, pos.y, pos.z),
                    "orientation": (ori.x, ori.y, ori.z, ori.w)
                },
                "data": grid_2d
            }

        if parsed_msg:
            if topic_name not in self.active_topics:
                print(f"[DDS Client] Discovered Physical Robot Topic: {topic_name}!")
                self.active_topics[topic_name] = {
                    "type": msg_type,
                    "count": 0,
                    "last_seen": now,
                    "hz": 0.0,
                    "latest_msg": parsed_msg
                }

            tinfo = self.active_topics[topic_name]
            tinfo["count"] += 1
            dt = now - tinfo["last_seen"]
            if dt > 0:
                tinfo["hz"] = 0.9 * tinfo["hz"] + 0.1 * (1.0 / dt) if tinfo["hz"] > 0 else 1.0 / dt
            tinfo["last_seen"] = now
            tinfo["latest_msg"] = parsed_msg

            if self.callback:
                self.callback(topic_name, parsed_msg)

    def stop(self):
        self.running = False
