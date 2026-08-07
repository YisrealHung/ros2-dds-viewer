"""
ros2-dds-viewer DDS Publisher — Refactored from dds_publisher.py
Handles all outgoing ROS 2 messages over CycloneDDS.
"""

import os
import sys
import math
import time
import uuid
from dataclasses import dataclass
from typing import Optional, List

if getattr(sys, 'frozen', False):
    BASE_DIR = os.path.dirname(sys.executable)
else:
    BASE_DIR = os.path.dirname(os.path.abspath(__file__))

XML_PATH = os.path.join(BASE_DIR, "dds_config.xml")
os.environ.setdefault("CYCLONEDDS_URI", XML_PATH)

import cyclonedds
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.pub import DataWriter
from cyclonedds.idl import IdlStruct
from cyclonedds.idl.types import sequence, array, float32, float64, uint32, int32, uint8
from cyclonedds.qos import Qos, Policy

# ══════════════════════════════════════════════════════════════════════════════
# IDL Structs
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
class Twist(IdlStruct, typename='geometry_msgs::msg::dds_::Twist_'):
    linear: Vector3
    angular: Vector3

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
class PoseStamped(IdlStruct, typename='geometry_msgs::msg::dds_::PoseStamped_'):
    header: Header
    pose: Pose

@dataclass
class PoseWithCovariance(IdlStruct, typename='geometry_msgs::msg::dds_::PoseWithCovariance_'):
    pose: Pose
    covariance: array[float64, 36]

@dataclass
class PoseWithCovarianceStamped(IdlStruct, typename='geometry_msgs::msg::dds_::PoseWithCovarianceStamped_'):
    header: Header
    pose: PoseWithCovariance

@dataclass
class UUIDMsg(IdlStruct, typename='unique_identifier_msgs::msg::dds_::UUID_'):
    uuid: array[uint8, 16]

@dataclass
class NavigateToPoseGoal(IdlStruct, typename='nav2_msgs::action::dds_::NavigateToPose_Goal_'):
    pose: PoseStamped
    behavior_tree: str

@dataclass
class SendGoalRequest(IdlStruct, typename='nav2_msgs::action::dds_::NavigateToPose_SendGoal_Request_'):
    goal_id: UUIDMsg
    goal: NavigateToPoseGoal

@dataclass
class FollowWaypointsGoal(IdlStruct, typename='nav2_msgs::action::dds_::FollowWaypoints_Goal_'):
    poses: sequence[PoseStamped]

@dataclass
class SendFollowWaypointsGoalRequest(IdlStruct, typename='nav2_msgs::action::dds_::FollowWaypoints_SendGoal_Request_'):
    goal_id: UUIDMsg
    goal: FollowWaypointsGoal

@dataclass
class NavigateThroughPosesGoal(IdlStruct, typename='nav2_msgs::action::dds_::NavigateThroughPoses_Goal_'):
    poses: sequence[PoseStamped]
    behavior_tree: str

@dataclass
class SendNavigateThroughPosesGoalRequest(IdlStruct, typename='nav2_msgs::action::dds_::NavigateThroughPoses_SendGoal_Request_'):
    goal_id: UUIDMsg
    goal: NavigateThroughPosesGoal

@dataclass
class GoalInfo(IdlStruct, typename='action_msgs::msg::dds_::GoalInfo_'):
    goal_id: UUIDMsg
    stamp: Time

@dataclass
class CancelGoalRequest(IdlStruct, typename='action_msgs::srv::dds_::CancelGoal_Request_'):
    goal_info: GoalInfo


# ══════════════════════════════════════════════════════════════════════════════
# Helpers
# ══════════════════════════════════════════════════════════════════════════════

def _now():
    t = time.time()
    sec = int(t)
    nsec = int((t - sec) * 1e9)
    return Time(sec=sec, nanosec=nsec)

def yaw_to_quaternion(yaw: float) -> Quaternion:
    half = yaw * 0.5
    return Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))

def new_uuid() -> UUIDMsg:
    return UUIDMsg(uuid=list(uuid.uuid4().bytes))


# ══════════════════════════════════════════════════════════════════════════════
# DDSPublisher
# ══════════════════════════════════════════════════════════════════════════════

class DDSPublisher:
    """Manages all DDS DataWriters for outgoing ROS 2 messages."""

    def __init__(self, domain_id: int = 0):
        self.domain_id = domain_id
        self._writers = {}
        self._init()

    def _init(self):
        try:
            dp = DomainParticipant(self.domain_id)
            self._dp = dp

            qos_vol = Qos(
                Policy.Reliability.Reliable(max_blocking_time=100_000_000),
                Policy.Durability.Volatile
            )
            qos_be = Qos(Policy.Reliability.BestEffort, Policy.Durability.Volatile)

            def W(topic_name, msg_cls, qos):
                t = Topic(dp, topic_name, msg_cls)
                return DataWriter(dp, t, qos=qos)

            self._writers = {
                "goal_pose":         W('rt/goal_pose', PoseStamped, qos_vol),
                "navigate_rq":       W('rq/navigate_to_pose/_action/send_goalRequest', SendGoalRequest, qos_vol),
                "navigate_rt":       W('rt/navigate_to_pose/_action/send_goal', SendGoalRequest, qos_vol),
                "follow_rq":         W('rq/follow_waypoints/_action/send_goalRequest', SendFollowWaypointsGoalRequest, qos_vol),
                "through_rq":        W('rq/navigate_through_poses/_action/send_goalRequest', SendNavigateThroughPosesGoalRequest, qos_vol),
                "cancel_np":         W('rq/navigate_to_pose/_action/cancel_goalRequest', CancelGoalRequest, qos_vol),
                "cancel_fw":         W('rq/follow_waypoints/_action/cancel_goalRequest', CancelGoalRequest, qos_vol),
                "cancel_tp":         W('rq/navigate_through_poses/_action/cancel_goalRequest', CancelGoalRequest, qos_vol),
                "initialpose":       W('rt/initialpose', PoseWithCovarianceStamped, qos_vol),
                "cmd_vel_rel":       W('rt/cmd_vel', Twist, qos_vol),
                "cmd_vel_be":        W('rt/cmd_vel', Twist, qos_be),
                "cmd_vel_teleop_rel":W('rt/cmd_vel_teleop', Twist, qos_vol),
                "cmd_vel_teleop_be": W('rt/cmd_vel_teleop', Twist, qos_be),
                "cmd_vel_nav_rel":   W('rt/cmd_vel_nav', Twist, qos_vol),
                "cmd_vel_nav_be":    W('rt/cmd_vel_nav', Twist, qos_be),
            }
            print(f"[DDSPublisher] All DataWriters initialized on Domain {self.domain_id}")
        except Exception as e:
            print(f"[DDSPublisher Error] {e}")
            import traceback; traceback.print_exc()

    def _write(self, key: str, msg):
        w = self._writers.get(key)
        if w:
            try:
                w.write(msg)
            except Exception as e:
                print(f"[DDSPublisher] Write error on {key}: {e}")

    # ── Public API ────────────────────────────────────────────────────────────

    def publish_initial_pose(self, x: float, y: float, yaw: float, frame_id: str = "map"):
        q = yaw_to_quaternion(yaw)
        cov = [0.0] * 36
        cov[0] = 0.25; cov[7] = 0.25; cov[35] = 0.068
        msg = PoseWithCovarianceStamped(
            header=Header(stamp=_now(), frame_id=frame_id),
            pose=PoseWithCovariance(
                pose=Pose(position=Vector3(x=x, y=y, z=0.0), orientation=q),
                covariance=cov
            )
        )
        self._write("initialpose", msg)
        print(f"[DDSPublisher] /initialpose ({frame_id}): x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f}°")

    def publish_goal_pose(self, x: float, y: float, yaw: float, frame_id: str = "map"):
        q = yaw_to_quaternion(yaw)
        pose_stamped = PoseStamped(
            header=Header(stamp=_now(), frame_id=frame_id),
            pose=Pose(position=Vector3(x=x, y=y, z=0.0), orientation=q)
        )
        self._write("goal_pose", pose_stamped)
        req = SendGoalRequest(
            goal_id=new_uuid(),
            goal=NavigateToPoseGoal(pose=pose_stamped, behavior_tree="")
        )
        self._write("navigate_rq", req)
        self._write("navigate_rt", req)
        print(f"[DDSPublisher] /goal_pose + /navigate_to_pose ({frame_id}): ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)")

    def publish_follow_waypoints(self, waypoints: List[dict], frame_id: str = "map"):
        poses = [
            PoseStamped(
                header=Header(stamp=_now(), frame_id=frame_id),
                pose=Pose(
                    position=Vector3(x=float(wp["x"]), y=float(wp["y"]), z=0.0),
                    orientation=yaw_to_quaternion(float(wp["yaw"]))
                )
            )
            for wp in waypoints
        ]
        req = SendFollowWaypointsGoalRequest(
            goal_id=new_uuid(),
            goal=FollowWaypointsGoal(poses=poses)
        )
        self._write("follow_rq", req)
        print(f"[DDSPublisher] /follow_waypoints: {len(waypoints)} waypoints dispatched")

    def publish_nav_through_poses(self, waypoints: List[dict], frame_id: str = "map"):
        poses = [
            PoseStamped(
                header=Header(stamp=_now(), frame_id=frame_id),
                pose=Pose(
                    position=Vector3(x=float(wp["x"]), y=float(wp["y"]), z=0.0),
                    orientation=yaw_to_quaternion(float(wp["yaw"]))
                )
            )
            for wp in waypoints
        ]
        req = SendNavigateThroughPosesGoalRequest(
            goal_id=new_uuid(),
            goal=NavigateThroughPosesGoal(poses=poses, behavior_tree="")
        )
        self._write("through_rq", req)
        print(f"[DDSPublisher] /navigate_through_poses: {len(waypoints)} waypoints dispatched")

    def cancel_all_navigation_goals(self):
        req = CancelGoalRequest(
            goal_info=GoalInfo(goal_id=UUIDMsg(uuid=[0]*16), stamp=Time(sec=0, nanosec=0))
        )
        for k in ("cancel_np", "cancel_fw", "cancel_tp"):
            self._write(k, req)
        print("[DDSPublisher] Cancel sent to all Nav2 action servers")

    def publish_cmd_vel(self, linear_x: float, angular_z: float, linear_y: float = 0.0):
        msg = Twist(
            linear=Vector3(x=float(linear_x), y=float(linear_y), z=0.0),
            angular=Vector3(x=0.0, y=0.0, z=float(angular_z))
        )
        for k in ("cmd_vel_rel", "cmd_vel_be", "cmd_vel_teleop_rel", "cmd_vel_teleop_be",
                  "cmd_vel_nav_rel", "cmd_vel_nav_be"):
            self._write(k, msg)
