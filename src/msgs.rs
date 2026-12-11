//! ROS 2 message definitions (CDR wire layout via serde).
//!
//! Field order must match the `.msg` definitions exactly, because CDR is
//! positional. Only the messages this viewer needs are defined.

use serde::{Deserialize, Deserializer, Serialize, Serializer, ser::SerializeStruct};
use serde_big_array::BigArray;

pub use ros2_client::builtin_interfaces::Time;

// ── std_msgs ────────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Header {
    pub stamp: Time,
    pub frame_id: String,
}

impl Default for Header {
    fn default() -> Self {
        Header {
            stamp: Time::ZERO,
            frame_id: String::new(),
        }
    }
}

impl Header {
    pub fn now(frame_id: &str) -> Self {
        Header {
            stamp: Time::now(),
            frame_id: frame_id.to_owned(),
        }
    }
}

// ── geometry_msgs ───────────────────────────────────────────────────────────

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct Vector3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// `geometry_msgs/Point` has the same layout as `Vector3`.
pub type Point = Vector3;

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct Point32 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Quaternion {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

impl Default for Quaternion {
    fn default() -> Self {
        Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }
    }
}

impl Quaternion {
    pub fn from_yaw(yaw: f64) -> Self {
        let h = yaw * 0.5;
        Quaternion {
            x: 0.0,
            y: 0.0,
            z: h.sin(),
            w: h.cos(),
        }
    }
    pub fn yaw(&self) -> f64 {
        let siny = 2.0 * (self.w * self.z + self.x * self.y);
        let cosy = 1.0 - 2.0 * (self.y * self.y + self.z * self.z);
        siny.atan2(cosy)
    }
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct Pose {
    pub position: Point,
    pub orientation: Quaternion,
}

impl Pose {
    pub fn planar(x: f64, y: f64, yaw: f64) -> Self {
        Pose {
            position: Point { x, y, z: 0.0 },
            orientation: Quaternion::from_yaw(yaw),
        }
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PoseStamped {
    pub header: Header,
    pub pose: Pose,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PoseWithCovariance {
    pub pose: Pose,
    #[serde(with = "BigArray")]
    pub covariance: [f64; 36],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PoseWithCovarianceStamped {
    pub header: Header,
    pub pose: PoseWithCovariance,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct Twist {
    pub linear: Vector3,
    pub angular: Vector3,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TwistStamped {
    pub header: Header,
    pub twist: Twist,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Polygon {
    pub points: Vec<Point32>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PolygonStamped {
    pub header: Header,
    pub polygon: Polygon,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct Transform {
    pub translation: Vector3,
    pub rotation: Quaternion,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TransformStamped {
    pub header: Header,
    pub child_frame_id: String,
    pub transform: Transform,
}

// ── tf2_msgs ────────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TFMessage {
    pub transforms: Vec<TransformStamped>,
}

// ── sensor_msgs ─────────────────────────────────────────────────────────────

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LaserScan {
    pub header: Header,
    pub angle_min: f32,
    pub angle_max: f32,
    pub angle_increment: f32,
    pub time_increment: f32,
    pub scan_time: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub ranges: Vec<f32>,
    pub intensities: Vec<f32>,
}

// ── nav_msgs / map_msgs ─────────────────────────────────────────────────────

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MapMetaData {
    pub map_load_time: Time,
    pub resolution: f32,
    pub width: u32,
    pub height: u32,
    pub origin: Pose,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OccupancyGrid {
    pub header: Header,
    pub info: MapMetaData,
    pub data: Vec<i8>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct OccupancyGridUpdate {
    pub header: Header,
    pub x: i32,
    pub y: i32,
    pub width: u32,
    pub height: u32,
    pub data: Vec<i8>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Path {
    pub header: Header,
    pub poses: Vec<PoseStamped>,
}

// ── nav2_msgs action goals ──────────────────────────────────────────────────

/// Which Nav2 message layout the robot uses. The goal layouts of
/// `FollowWaypoints` differ between Humble and Iron/Jazzy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Nav2Layout {
    /// ROS 2 Humble.
    Humble,
    /// ROS 2 Iron / Jazzy.
    Jazzy,
}

/// `nav2_msgs/action/NavigateToPose` goal (same layout in Humble and Jazzy).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct NavigateToPoseGoal {
    pub pose: PoseStamped,
    pub behavior_tree: String,
}

/// `nav2_msgs/action/NavigateThroughPoses` goal (same layout in Humble and Jazzy).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct NavigateThroughPosesGoal {
    pub poses: Vec<PoseStamped>,
    pub behavior_tree: String,
}

/// `nav2_msgs/action/FollowWaypoints` goal.
///
/// * Humble: `PoseStamped[] poses`
/// * Iron/Jazzy: `uint32 number_of_loops, uint32 goal_index, PoseStamped[] poses`
#[derive(Debug, Clone)]
pub struct FollowWaypointsGoal {
    pub layout: Nav2Layout,
    pub poses: Vec<PoseStamped>,
}

impl Serialize for FollowWaypointsGoal {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        match self.layout {
            Nav2Layout::Humble => {
                let mut st = s.serialize_struct("FollowWaypointsGoal", 1)?;
                st.serialize_field("poses", &self.poses)?;
                st.end()
            }
            Nav2Layout::Jazzy => {
                let mut st = s.serialize_struct("FollowWaypointsGoal", 3)?;
                st.serialize_field("number_of_loops", &0u32)?;
                st.serialize_field("goal_index", &0u32)?;
                st.serialize_field("poses", &self.poses)?;
                st.end()
            }
        }
    }
}

impl<'de> Deserialize<'de> for FollowWaypointsGoal {
    // Only needed to satisfy the `Message` bound; the viewer never receives goals.
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        struct Humble {
            poses: Vec<PoseStamped>,
        }
        let h = Humble::deserialize(d)?;
        Ok(FollowWaypointsGoal {
            layout: Nav2Layout::Humble,
            poses: h.poses,
        })
    }
}

impl ros2_client::Message for Header {}
impl ros2_client::Message for PoseStamped {}
impl ros2_client::Message for PoseWithCovarianceStamped {}
impl ros2_client::Message for Twist {}
impl ros2_client::Message for TwistStamped {}
impl ros2_client::Message for PolygonStamped {}
impl ros2_client::Message for TFMessage {}
impl ros2_client::Message for LaserScan {}
impl ros2_client::Message for OccupancyGrid {}
impl ros2_client::Message for OccupancyGridUpdate {}
impl ros2_client::Message for Path {}
impl ros2_client::Message for NavigateToPoseGoal {}
impl ros2_client::Message for NavigateThroughPosesGoal {}
impl ros2_client::Message for FollowWaypointsGoal {}

// ── nav2_msgs/srv/SaveMap ───────────────────────────────────────────────────

/// Request for Nav2's map_saver (`/map_saver/save_map`). The map is written
/// on the robot: `<map_url>.yaml` and `<map_url>.<image_format>`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SaveMapRequest {
    pub map_topic: String,
    pub map_url: String,
    pub image_format: String,
    pub map_mode: String,
    pub free_thresh: f32,
    pub occupied_thresh: f32,
}
impl ros2_client::Message for SaveMapRequest {}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SaveMapResponse {
    pub result: bool,
}
impl ros2_client::Message for SaveMapResponse {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quaternion_yaw_roundtrip() {
        for deg in [-170.0f64, -90.0, 0.0, 45.0, 179.0] {
            let yaw = deg.to_radians();
            assert!((Quaternion::from_yaw(yaw).yaw() - yaw).abs() < 1e-9);
        }
    }
}
