//! Interop probe: talk to a real ROS 2 robot (or a fake Nav2) and report
//! whether topics and Nav2 actions work with the chosen RMW mapping.
//!
//!     cargo run --example probe_nav2 -- <domain_id> <fastdds|cyclone> [humble|jazzy] [interface_ip]
//!
//! The remote side should publish std_msgs/String on /probe_heartbeat
//! (see the README) so that discovery and topic traffic can be told apart
//! from action (service) problems.

use std::net::IpAddr;
use std::time::{Duration, Instant};

use ros2_client::{
    Context, MessageTypeName, Name, NodeName, NodeOptions, QosProfile, action_msgs::GoalStatusEnum,
};
use ros2_dds_viewer::dds::{
    ActionKind, Command, ConnectConfig, DdsHandle, Event, Pose2, RobotRmw, build_participant,
};
use ros2_dds_viewer::msgs::Nav2Layout;
use serde::{Deserialize, Serialize};

#[derive(Debug, Serialize, Deserialize)]
struct StringMsg {
    data: String,
}
impl ros2_client::Message for StringMsg {}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let domain_id: u16 = args.first().and_then(|a| a.parse().ok()).unwrap_or(0);
    let rmw = match args.get(1).map(String::as_str) {
        Some("cyclone") => RobotRmw::CycloneDds,
        _ => RobotRmw::FastDds,
    };
    let nav2 = match args.get(2).map(String::as_str) {
        Some("jazzy") => Nav2Layout::Jazzy,
        _ => Nav2Layout::Humble,
    };
    let interface: Option<IpAddr> = args.get(3).and_then(|a| a.parse().ok());
    println!("probe: domain {domain_id}, {rmw:?}, {nav2:?}, interface {interface:?}");

    // 1. Discovery + topic traffic.
    let ctx =
        Context::from_domain_participant(build_participant(domain_id, interface).unwrap()).unwrap();
    let mut node = ctx
        .new_node(
            NodeName::new("/", "probe").unwrap(),
            NodeOptions::new().enable_rosout(false),
        )
        .unwrap();
    let qos = QosProfile::publisher_default();
    let topic = node
        .create_topic(
            &Name::new("/", "probe_heartbeat").unwrap(),
            MessageTypeName::new("std_msgs", "String"),
            &qos,
        )
        .unwrap();
    let hb = node
        .create_subscription::<StringMsg>(&topic, Some(qos))
        .unwrap();
    let t0 = Instant::now();
    let mut got_hb = false;
    while t0.elapsed() < Duration::from_secs(20) {
        if let Ok(Some((m, _))) = hb.take() {
            println!(
                "[ok] topic: /probe_heartbeat = {:?} after {:.1}s",
                m.data,
                t0.elapsed().as_secs_f32()
            );
            got_hb = true;
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    if !got_hb {
        println!(
            "[FAIL] no /probe_heartbeat in 20 s: discovery or network problem, not an action problem"
        );
        std::process::exit(2);
    }

    // 2. Actions through the same worker the viewer uses.
    let (tx, rx) = crossbeam_channel::unbounded();
    let cfg = ConnectConfig {
        domain_id,
        interface,
        rmw,
        nav2,
        twist_stamped: false,
    };
    let dds = DdsHandle::connect(cfg, tx, egui::Context::default()).unwrap();
    std::thread::sleep(Duration::from_secs(3)); // let the action endpoints match

    let mut all_ok = true;
    let pose = |x| Pose2 {
        x,
        y: 0.0,
        yaw: 0.0,
    };
    for (kind, poses) in [
        (ActionKind::NavigateToPose, vec![pose(1.0)]),
        (ActionKind::FollowWaypoints, vec![pose(1.0), pose(2.0)]),
    ] {
        let sent = Instant::now();
        dds.send(Command::Goal(kind, poses));
        let mut result = None;
        while sent.elapsed() < Duration::from_secs(15) && result.is_none() {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(Event::GoalAccepted(k)) if k == kind => {
                    println!(
                        "  {kind:?}: accepted after {:.2}s",
                        sent.elapsed().as_secs_f32()
                    )
                }
                Ok(Event::GoalRejected(k, why)) if k == kind => result = Some(Err(why.to_string())),
                Ok(Event::GoalStatus(k, s)) if k == kind => {
                    println!("  {kind:?}: status {s:?}");
                    if matches!(
                        s,
                        GoalStatusEnum::Succeeded
                            | GoalStatusEnum::Aborted
                            | GoalStatusEnum::Canceled
                    ) {
                        result = Some(if s == GoalStatusEnum::Succeeded {
                            Ok(())
                        } else {
                            Err(format!("{s:?}"))
                        });
                    }
                }
                Ok(Event::Log(_, m))
                    if m.contains("goal") || m.contains("Goal") || m.contains("action") =>
                {
                    println!("  log: {m}")
                }
                _ => {}
            }
        }
        match result {
            Some(Ok(())) => println!(
                "[ok] {kind:?} succeeded in {:.2}s",
                sent.elapsed().as_secs_f32()
            ),
            Some(Err(e)) => {
                all_ok = false;
                println!("[FAIL] {kind:?}: {e}")
            }
            None => {
                all_ok = false;
                println!("[FAIL] {kind:?}: no result in 15 s")
            }
        }
    }

    // 3. Cancel (a separate service).
    let sent = Instant::now();
    dds.send(Command::Goal(ActionKind::NavigateToPose, vec![pose(3.0)]));
    let mut cancel_sent = false;
    let mut canceled = false;
    while sent.elapsed() < Duration::from_secs(10) && !canceled {
        match rx.recv_timeout(Duration::from_millis(100)) {
            Ok(Event::GoalStatus(ActionKind::NavigateToPose, s)) => {
                println!("  cancel test: status {s:?}");
                if s == GoalStatusEnum::Executing && !cancel_sent {
                    dds.send(Command::CancelAll);
                    cancel_sent = true;
                }
                canceled = s == GoalStatusEnum::Canceled;
                if matches!(s, GoalStatusEnum::Succeeded | GoalStatusEnum::Aborted) {
                    break;
                }
            }
            Ok(Event::GoalRejected(_, why)) => {
                println!("  cancel test: rejected {why}");
                break;
            }
            _ => {}
        }
    }
    if canceled {
        println!("[ok] cancel reported Canceled");
    } else {
        all_ok = false;
        println!("[FAIL] cancel did not report Canceled");
    }

    // 4. Teleop topic (the remote logs what it receives).
    for _ in 0..3 {
        dds.send(Command::CmdVel {
            linear: 0.05,
            angular: 0.0,
        });
        std::thread::sleep(Duration::from_millis(100));
    }
    std::thread::sleep(Duration::from_millis(800)); // deadman sends 0
    drop(dds);
    std::process::exit(if all_ok { 0 } else { 1 });
}
