"""
Native DDS RTPS Publisher for outgoing ROS 2 topics & Nav2 Actions over LAN.
Publishes Initial Pose (/initialpose) for AMCL, Nav2 Topic (/goal_pose), and Nav2 Action (/navigate_to_pose)
using native CycloneDDS C Engine DataWriters.
"""

import os
import sys
import math
import time
import uuid
from dataclasses import dataclass
from typing import Optional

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
from cyclonedds.pub import DataWriter
from cyclonedds.idl import IdlStruct
from cyclonedds.idl.types import sequence, array, float32, float64, uint32, int32, uint8
from cyclonedds.qos import Qos, Policy

# ================= ROS 2 IDL Message & Action Struct Definitions =================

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

# Nav2 Action Structs (NavigateToPose - single goal)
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

# Nav2 Action Structs (FollowWaypoints - multi goal server managed)
@dataclass
class FollowWaypointsGoal(IdlStruct, typename='nav2_msgs::action::dds_::FollowWaypoints_Goal_'):
    poses: sequence[PoseStamped]

@dataclass
class SendFollowWaypointsGoalRequest(IdlStruct, typename='nav2_msgs::action::dds_::FollowWaypoints_SendGoal_Request_'):
    goal_id: UUIDMsg
    goal: FollowWaypointsGoal

# Nav2 Action Structs (NavigateThroughPoses - smooth waypoint navigation server managed)
@dataclass
class NavigateThroughPosesGoal(IdlStruct, typename='nav2_msgs::action::dds_::NavigateThroughPoses_Goal_'):
    poses: sequence[PoseStamped]
    behavior_tree: str

@dataclass
class SendNavigateThroughPosesGoalRequest(IdlStruct, typename='nav2_msgs::action::dds_::NavigateThroughPoses_SendGoal_Request_'):
    goal_id: UUIDMsg
    goal: NavigateThroughPosesGoal

# Action Cancel Goal Request Struct
@dataclass
class GoalInfo(IdlStruct, typename='action_msgs::msg::dds_::GoalInfo_'):
    goal_id: UUIDMsg
    stamp: Time

@dataclass
class CancelGoalRequest(IdlStruct, typename='action_msgs::srv::dds_::CancelGoal_Request_'):
    goal_info: GoalInfo


def yaw_to_quaternion(yaw: float) -> Quaternion:
    half = yaw * 0.5
    return Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


class DDSPublisher:
    def __init__(self, domain_id: int = 0):
        self.domain_id = domain_id
        self.dp: Optional[DomainParticipant] = None
        self.writer_goal: Optional[DataWriter] = None
        self.writer_action: Optional[DataWriter] = None
        self.writer_follow_waypoints: Optional[DataWriter] = None
        self.writer_nav_through_poses: Optional[DataWriter] = None
        self.writer_cancel_np: Optional[DataWriter] = None
        self.writer_cancel_fw: Optional[DataWriter] = None
        self.writer_cancel_tp: Optional[DataWriter] = None
        self.writer_init: Optional[DataWriter] = None
        self.writer_cmd_vel_rel: Optional[DataWriter] = None
        self.writer_cmd_vel_be: Optional[DataWriter] = None
        self.writer_cmd_vel_teleop_rel: Optional[DataWriter] = None
        self.writer_cmd_vel_teleop_be: Optional[DataWriter] = None
        self.writer_cmd_vel_nav_rel: Optional[DataWriter] = None
        self.writer_cmd_vel_nav_be: Optional[DataWriter] = None
        self._init_publisher()

    def _init_publisher(self):
        try:
            self.dp = DomainParticipant(self.domain_id)

            qos_vol = Qos(
                Policy.Reliability.Reliable(max_blocking_time=100000000),
                Policy.Durability.Volatile
            )

            qos_be = Qos(
                Policy.Reliability.BestEffort,
                Policy.Durability.Volatile
            )

            # Topic 1: /goal_pose
            topic_goal = Topic(self.dp, 'rt/goal_pose', PoseStamped)
            self.writer_goal = DataWriter(self.dp, topic_goal, qos=qos_vol)

            # Action 2: /navigate_to_pose Action Goal Service
            topic_action_rq = Topic(self.dp, 'rq/navigate_to_pose/_action/send_goalRequest', SendGoalRequest)
            self.writer_action = DataWriter(self.dp, topic_action_rq, qos=qos_vol)

            topic_action_rt = Topic(self.dp, 'rt/navigate_to_pose/_action/send_goal', SendGoalRequest)
            self.writer_action_rt = DataWriter(self.dp, topic_action_rt, qos=qos_vol)

            # Action 3: /follow_waypoints Action Goal Service
            topic_fw_rq = Topic(self.dp, 'rq/follow_waypoints/_action/send_goalRequest', SendFollowWaypointsGoalRequest)
            self.writer_follow_waypoints = DataWriter(self.dp, topic_fw_rq, qos=qos_vol)

            # Action 4: /navigate_through_poses Action Goal Service
            topic_tp_rq = Topic(self.dp, 'rq/navigate_through_poses/_action/send_goalRequest', SendNavigateThroughPosesGoalRequest)
            self.writer_nav_through_poses = DataWriter(self.dp, topic_tp_rq, qos=qos_vol)

            # Action Cancel Goal Services
            topic_cnp = Topic(self.dp, 'rq/navigate_to_pose/_action/cancel_goalRequest', CancelGoalRequest)
            self.writer_cancel_np = DataWriter(self.dp, topic_cnp, qos=qos_vol)

            topic_cfw = Topic(self.dp, 'rq/follow_waypoints/_action/cancel_goalRequest', CancelGoalRequest)
            self.writer_cancel_fw = DataWriter(self.dp, topic_cfw, qos=qos_vol)

            topic_ctp = Topic(self.dp, 'rq/navigate_through_poses/_action/cancel_goalRequest', CancelGoalRequest)
            self.writer_cancel_tp = DataWriter(self.dp, topic_ctp, qos=qos_vol)

            # Topic 5: /initialpose
            topic_init = Topic(self.dp, 'rt/initialpose', PoseWithCovarianceStamped)
            self.writer_init = DataWriter(self.dp, topic_init, qos=qos_vol)

            # Topic 6: /cmd_vel, /cmd_vel_teleop, /cmd_vel_nav (Dual QoS: Reliable + BestEffort for 100% ROS 2 node compatibility)
            topic_cmd_vel = Topic(self.dp, 'rt/cmd_vel', Twist)
            self.writer_cmd_vel_rel = DataWriter(self.dp, topic_cmd_vel, qos=qos_vol)
            self.writer_cmd_vel_be = DataWriter(self.dp, topic_cmd_vel, qos=qos_be)

            topic_cmd_vel_teleop = Topic(self.dp, 'rt/cmd_vel_teleop', Twist)
            self.writer_cmd_vel_teleop_rel = DataWriter(self.dp, topic_cmd_vel_teleop, qos=qos_vol)
            self.writer_cmd_vel_teleop_be = DataWriter(self.dp, topic_cmd_vel_teleop, qos=qos_be)

            topic_cmd_vel_nav = Topic(self.dp, 'rt/cmd_vel_nav', Twist)
            self.writer_cmd_vel_nav_rel = DataWriter(self.dp, topic_cmd_vel_nav, qos=qos_vol)
            self.writer_cmd_vel_nav_be = DataWriter(self.dp, topic_cmd_vel_nav, qos=qos_be)

            print(f"[DDS Publisher] Native DataWriters (Dual QoS: Reliable & BestEffort) created for /cmd_vel, /cmd_vel_teleop, /cmd_vel_nav on Domain {self.domain_id}")
        except Exception as e:
            print(f"[DDS Publisher Error] {e}")

    def publish_cmd_vel(self, linear_x: float, angular_z: float, linear_y: float = 0.0):
        """Publish /cmd_vel, /cmd_vel_teleop, and /cmd_vel_nav (Twist) over Dual QoS to control robot movement."""
        msg = Twist(
            linear=Vector3(x=float(linear_x), y=float(linear_y), z=0.0),
            angular=Vector3(x=0.0, y=0.0, z=float(angular_z))
        )
        writers = (
            self.writer_cmd_vel_rel, self.writer_cmd_vel_be,
            self.writer_cmd_vel_teleop_rel, self.writer_cmd_vel_teleop_be,
            self.writer_cmd_vel_nav_rel, self.writer_cmd_vel_nav_be
        )
        for w in writers:
            if w:
                try:
                    w.write(msg)
                except Exception:
                    pass



    def publish_initial_pose(self, x: float, y: float, yaw: float, frame_id: str = "map"):
        """Publish /initialpose (PoseWithCovarianceStamped) to AMCL localization."""
        if not self.writer_init:
            print("[DDS Publisher Error] DataWriter for /initialpose not initialized")
            return

        now_sec = int(time.time())
        now_nsec = int((time.time() - now_sec) * 1e9)
        q = yaw_to_quaternion(yaw)

        cov = [0.0] * 36
        cov[0] = 0.25      # X covariance
        cov[7] = 0.25      # Y covariance
        cov[35] = 0.068    # Yaw covariance

        msg = PoseWithCovarianceStamped(
            header=Header(stamp=Time(sec=now_sec, nanosec=now_nsec), frame_id=frame_id),
            pose=PoseWithCovariance(
                pose=Pose(
                    position=Vector3(x=float(x), y=float(y), z=0.0),
                    orientation=q
                ),
                covariance=cov
            )
        )
        self.writer_init.write(msg)
        print(f"[DDS Publisher] Native Write /initialpose ({frame_id}): x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f}°")

    def publish_goal_pose(self, x: float, y: float, yaw: float, frame_id: str = "map"):
        """
        Publish BOTH to /goal_pose topic AND Nav2 /navigate_to_pose Action!
        Triggers Nav2 Single Goal navigation pipeline.
        """
        now_sec = int(time.time())
        now_nsec = int((time.time() - now_sec) * 1e9)
        q = yaw_to_quaternion(yaw)

        pose_stamped = PoseStamped(
            header=Header(stamp=Time(sec=now_sec, nanosec=now_nsec), frame_id=frame_id),
            pose=Pose(
                position=Vector3(x=float(x), y=float(y), z=0.0),
                orientation=q
            )
        )

        # 1. Topic Write: /goal_pose
        if self.writer_goal:
            self.writer_goal.write(pose_stamped)
            print(f"[DDS Publisher] Native Topic Write /goal_pose ({frame_id}): x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f}°")

        # 2. Action Goal Write: /navigate_to_pose Action Goal (Service rq & Topic rt)
        if self.writer_action or self.writer_action_rt:
            u_bytes = list(uuid.uuid4().bytes)
            action_req = SendGoalRequest(
                goal_id=UUIDMsg(uuid=u_bytes),
                goal=NavigateToPoseGoal(
                    pose=pose_stamped,
                    behavior_tree=""
                )
            )
            if self.writer_action:
                self.writer_action.write(action_req)
            if self.writer_action_rt:
                self.writer_action_rt.write(action_req)
            print(f"[DDS Publisher] Native Action Write /navigate_to_pose ({frame_id}): x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f}°")

    def publish_follow_waypoints(self, waypoints: list, frame_id: str = "map"):
        """
        Publish multi-waypoint sequence directly to Nav2 /follow_waypoints Action Server.
        Nav2 manages waypoint sequencing internally on the robot server side.
        Closing the GUI client window will NOT cancel or interrupt the robot's navigation!
        """
        if not self.writer_follow_waypoints:
            print("[DDS Publisher Error] DataWriter for /follow_waypoints not initialized")
            return

        now_sec = int(time.time())
        now_nsec = int((time.time() - now_sec) * 1e9)

        poses_list = []
        for wp in waypoints:
            q = yaw_to_quaternion(wp["yaw"])
            ps = PoseStamped(
                header=Header(stamp=Time(sec=now_sec, nanosec=now_nsec), frame_id=frame_id),
                pose=Pose(
                    position=Vector3(x=float(wp["x"]), y=float(wp["y"]), z=0.0),
                    orientation=q
                )
            )
            poses_list.append(ps)

        u_bytes = list(uuid.uuid4().bytes)
        action_req = SendFollowWaypointsGoalRequest(
            goal_id=UUIDMsg(uuid=u_bytes),
            goal=FollowWaypointsGoal(poses=poses_list)
        )
        if self.writer_follow_waypoints:
            self.writer_follow_waypoints.write(action_req)
        print(f"[DDS Publisher] Native Action Write /follow_waypoints ({frame_id}): {len(waypoints)} waypoints dispatched to Nav2 Action Server.")

    def publish_nav_through_poses(self, waypoints: list, frame_id: str = "map"):
        """
        Publish multi-waypoint sequence directly to Nav2 /navigate_through_poses Action Server.
        Nav2 smoothly passes through all waypoints without stopping, navigating to the final target pose.
        """
        if not self.writer_nav_through_poses:
            print("[DDS Publisher Error] DataWriter for /navigate_through_poses not initialized")
            return

        now_sec = int(time.time())
        now_nsec = int((time.time() - now_sec) * 1e9)

        poses_list = []
        for wp in waypoints:
            q = yaw_to_quaternion(wp["yaw"])
            ps = PoseStamped(
                header=Header(stamp=Time(sec=now_sec, nanosec=now_nsec), frame_id=frame_id),
                pose=Pose(
                    position=Vector3(x=float(wp["x"]), y=float(wp["y"]), z=0.0),
                    orientation=q
                )
            )
            poses_list.append(ps)

        u_bytes = list(uuid.uuid4().bytes)
        action_req = SendNavigateThroughPosesGoalRequest(
            goal_id=UUIDMsg(uuid=u_bytes),
            goal=NavigateThroughPosesGoal(
                poses=poses_list,
                behavior_tree=""
            )
        )
        if self.writer_nav_through_poses:
            self.writer_nav_through_poses.write(action_req)
        print(f"[DDS Publisher] Native Action Write /navigate_through_poses ({frame_id}): {len(waypoints)} waypoints dispatched to Nav2 Action Server.")

    def cancel_all_navigation_goals(self):
        """Publish CancelGoalRequest to all Nav2 action servers to immediately abort active goals."""
        req = CancelGoalRequest(
            goal_info=GoalInfo(
                goal_id=UUIDMsg(uuid=[0] * 16),
                stamp=Time(sec=0, nanosec=0)
            )
        )
        if self.writer_cancel_np:
            self.writer_cancel_np.write(req)
        if self.writer_cancel_fw:
            self.writer_cancel_fw.write(req)
        if self.writer_cancel_tp:
            self.writer_cancel_tp.write(req)
        print("[DDS Publisher] Sent Cancel Goal Request to Nav2 (/navigate_to_pose, /follow_waypoints, /navigate_through_poses).")
