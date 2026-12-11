//! Simulated Nav2 robot for trying the viewer without hardware.
//!
//!     cargo run --example mock_robot -- [domain_id] [humble|jazzy] [fastdds|cyclone]
//!
//! Then start the viewer, pick the same ROS_DOMAIN_ID and press Connect.

#[path = "../tests/common/mock.rs"]
mod mock;

use std::time::Duration;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let domain_id = args.first().and_then(|a| a.parse().ok()).unwrap_or(0);
    let nav2 = match args.get(1).map(String::as_str) {
        Some("jazzy") => ros2_dds_viewer::msgs::Nav2Layout::Jazzy,
        _ => ros2_dds_viewer::msgs::Nav2Layout::Humble,
    };
    let mapping = match args.get(2).map(String::as_str) {
        Some("cyclone") => ros2_client::ServiceMapping::Cyclone,
        _ => ros2_client::ServiceMapping::Enhanced,
    };
    println!("mock robot: domain {domain_id}, {nav2:?}, {mapping:?}. Ctrl+C to stop.");
    let _robot = mock::MockRobot::start(mock::MockConfig {
        domain_id,
        mapping,
        nav2,
        per_pose: Duration::from_secs(3),
    });
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}
