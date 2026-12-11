//! Checks against a real ROS 2 system (a robot, or Nav2 in WSL). Ignored by
//! default; run explicitly:
//!
//!     $env:ROS2_TEST_DOMAIN = "0"            # default 0
//!     $env:ROS2_TEST_RMW = "fastdds"         # or cyclone
//!     $env:ROS2_TEST_IFACE = "192.168.32.1"  # optional; default: all usable
//!     $env:ROS2_TEST_MAP_PATH = "/tmp/viewer_test_map"
//!     cargo test --test real_robot -- --ignored --nocapture
//!
//! `save_map_on_robot` needs Nav2's map_saver_server (started by Nav2 SLAM,
//! e.g. scripts/wsl/tb3_slam.sh) and writes ROS2_TEST_MAP_PATH.{yaml,pgm}
//! on the robot.

use std::net::IpAddr;
use std::time::{Duration, Instant};

use ros2_dds_viewer::dds::{Command, ConnectConfig, DdsHandle, Event, RobotRmw};
use ros2_dds_viewer::msgs::Nav2Layout;

fn connect() -> (DdsHandle, crossbeam_channel::Receiver<Event>) {
    let domain_id = std::env::var("ROS2_TEST_DOMAIN")
        .ok()
        .and_then(|d| d.parse().ok())
        .unwrap_or(0);
    let rmw = match std::env::var("ROS2_TEST_RMW").as_deref() {
        Ok("cyclone") => RobotRmw::CycloneDds,
        _ => RobotRmw::FastDds,
    };
    let interface: Option<IpAddr> = std::env::var("ROS2_TEST_IFACE")
        .ok()
        .and_then(|i| i.parse().ok());
    println!("domain {domain_id}, {rmw:?}, interface {interface:?}");
    let (tx, rx) = crossbeam_channel::unbounded();
    let cfg = ConnectConfig {
        domain_id,
        interface,
        rmw,
        nav2: Nav2Layout::Humble,
        twist_stamped: false,
    };
    (
        DdsHandle::connect(cfg, tx, egui::Context::default()).expect("connect"),
        rx,
    )
}

/// Wait for the first /map, printing what arrives; returns seconds taken.
fn wait_for_map(rx: &crossbeam_channel::Receiver<Event>) -> f32 {
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_secs(30) {
        match rx.recv_timeout(Duration::from_millis(200)) {
            Ok(Event::Log(_, m)) => println!("  [{:5.1}s] {m}", t0.elapsed().as_secs_f32()),
            Ok(Event::Map(_)) => return t0.elapsed().as_secs_f32(),
            _ => {}
        }
    }
    panic!("no /map within 30 s");
}

#[test]
#[ignore]
fn receives_map() {
    let (_dds, rx) = connect();
    println!("first /map after {:.1}s", wait_for_map(&rx));
}

#[test]
#[ignore]
fn save_map_on_robot() {
    let path =
        std::env::var("ROS2_TEST_MAP_PATH").unwrap_or_else(|_| "/tmp/viewer_test_map".into());
    let (dds, rx) = connect();
    wait_for_map(&rx);
    std::thread::sleep(Duration::from_secs(2)); // let the service endpoints match
    let sent = Instant::now();
    dds.send(Command::SaveMap(path.clone()));
    loop {
        match rx
            .recv_timeout(Duration::from_secs(30))
            .expect("no MapSaved event")
        {
            Event::MapSaved(r) => {
                println!("MapSaved after {:.1}s: {r:?}", sent.elapsed().as_secs_f32());
                assert_eq!(r, Ok(path));
                break;
            }
            Event::Log(_, m) => println!("  {m}"),
            _ => {}
        }
    }
}
