//! End-to-end tests over real DDS (same host) against the mock robot.
//!
//! Each test uses its own domain id so tests can run in parallel and never
//! talk to a real robot on domain 0.

mod common;

use std::time::{Duration, Instant};

use crossbeam_channel::Receiver;
use ros2_client::{ServiceMapping, action_msgs::GoalStatusEnum};

use common::mock::{MockConfig, MockRobot};
use ros2_dds_viewer::colors::MapLayer;
use ros2_dds_viewer::dds::{ActionKind, Command, ConnectConfig, DdsHandle, Event, Pose2, RobotRmw};
use ros2_dds_viewer::msgs::Nav2Layout;

const DISCOVERY: Duration = Duration::from_secs(20);

fn start(
    domain_id: u16,
    rmw: RobotRmw,
    nav2: Nav2Layout,
) -> (MockRobot, DdsHandle, Receiver<Event>) {
    let mapping = match rmw {
        RobotRmw::FastDds => ServiceMapping::Enhanced,
        RobotRmw::CycloneDds => ServiceMapping::Cyclone,
    };
    let robot = MockRobot::start(MockConfig {
        domain_id,
        mapping,
        nav2,
        per_pose: Duration::from_millis(500),
    });
    let (tx, rx) = crossbeam_channel::unbounded();
    let cfg = ConnectConfig {
        domain_id,
        interface: None,
        rmw,
        nav2,
        twist_stamped: false,
    };
    let dds = DdsHandle::connect(cfg, tx, egui::Context::default()).expect("connect");
    (robot, dds, rx)
}

/// Wait until `pred` matches an event; returns it. Panics on timeout.
fn wait_for<T>(
    rx: &Receiver<Event>,
    timeout: Duration,
    what: &str,
    mut pred: impl FnMut(&Event) -> Option<T>,
) -> T {
    let deadline = Instant::now() + timeout;
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        match rx.recv_timeout(left) {
            Ok(ev) => {
                if let Event::Disconnected(m) = &ev {
                    panic!("disconnected while waiting for {what}: {m}");
                }
                if let Some(v) = pred(&ev) {
                    return v;
                }
            }
            Err(_) => panic!("timed out waiting for {what}"),
        }
    }
}

fn wait_ready(rx: &Receiver<Event>, dds: &DdsHandle) {
    wait_for(rx, DISCOVERY, "static map", |e| match e {
        Event::Map(g) if g.layer == MapLayer::Static => Some(()),
        _ => None,
    });
    wait_for(rx, DISCOVERY, "scan", |e| {
        matches!(e, Event::Scan { .. }).then_some(())
    });
    let deadline = Instant::now() + DISCOVERY;
    while dds.tf.read().unwrap().lookup("map", "base_scan").is_none() {
        assert!(
            Instant::now() < deadline,
            "TF map -> base_scan never became available"
        );
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// Collect goal events until a terminal status for `kind` arrives.
fn goal_events(
    rx: &Receiver<Event>,
    kind: ActionKind,
    timeout: Duration,
) -> Vec<(ActionKind, GoalStatusEnum)> {
    let mut seen = Vec::new();
    wait_for(rx, timeout, "terminal goal status", |e| match e {
        Event::GoalRejected(k, why) => panic!("{k:?} rejected: {why}"),
        Event::GoalStatus(k, s) => {
            seen.push((*k, *s));
            (*k == kind
                && matches!(
                    s,
                    GoalStatusEnum::Succeeded | GoalStatusEnum::Canceled | GoalStatusEnum::Aborted
                ))
            .then_some(())
        }
        _ => None,
    });
    seen
}

fn p(x: f64, y: f64) -> Pose2 {
    Pose2 { x, y, yaw: 0.0 }
}

#[test]
fn navigate_to_pose_succeeds_and_matches_goal_id() {
    let (_robot, dds, rx) = start(61, RobotRmw::FastDds, Nav2Layout::Humble);
    wait_ready(&rx, &dds);

    dds.send(Command::Goal(ActionKind::NavigateToPose, vec![p(1.0, 0.5)]));
    wait_for(&rx, Duration::from_secs(10), "goal accepted", |e| match e {
        Event::GoalAccepted(ActionKind::NavigateToPose) => Some(()),
        Event::GoalRejected(_, why) => panic!("rejected: {why}"),
        _ => None,
    });
    let seen = goal_events(&rx, ActionKind::NavigateToPose, Duration::from_secs(10));
    assert_eq!(
        seen.last(),
        Some(&(ActionKind::NavigateToPose, GoalStatusEnum::Succeeded)),
        "{seen:?}"
    );
}

#[test]
fn follow_waypoints_is_not_finished_by_internal_nav_goals() {
    let (robot, dds, rx) = start(62, RobotRmw::FastDds, Nav2Layout::Humble);
    wait_ready(&rx, &dds);

    let sent = Instant::now();
    dds.send(Command::Goal(
        ActionKind::FollowWaypoints,
        vec![p(1.0, 0.0), p(2.0, 0.0), p(3.0, 0.0)],
    ));
    let seen = goal_events(&rx, ActionKind::FollowWaypoints, Duration::from_secs(15));

    // The mock reported internal NavigateToPose SUCCEEDED after each waypoint;
    // none of them may leak into our events.
    assert!(
        seen.iter().all(|(k, _)| *k == ActionKind::FollowWaypoints),
        "{seen:?}"
    );
    assert_eq!(seen.last().unwrap().1, GoalStatusEnum::Succeeded);
    // 3 waypoints × 0.5 s: finishing early would mean the old bug.
    assert!(
        sent.elapsed() >= Duration::from_millis(1400),
        "finished after {:?}",
        sent.elapsed()
    );
    assert_eq!(robot.state.lock().unwrap().follow_goals, vec![3]);
}

#[test]
fn follow_waypoints_jazzy_layout() {
    let (robot, dds, rx) = start(63, RobotRmw::FastDds, Nav2Layout::Jazzy);
    wait_ready(&rx, &dds);
    dds.send(Command::Goal(
        ActionKind::FollowWaypoints,
        vec![p(1.0, 0.0), p(1.5, 1.0)],
    ));
    let seen = goal_events(&rx, ActionKind::FollowWaypoints, Duration::from_secs(15));
    assert_eq!(seen.last().unwrap().1, GoalStatusEnum::Succeeded);
    assert_eq!(
        robot.state.lock().unwrap().follow_goals,
        vec![2],
        "server must parse the Jazzy layout"
    );
}

#[test]
fn cancel_reports_canceled_not_aborted() {
    let (robot, dds, rx) = start(64, RobotRmw::FastDds, Nav2Layout::Humble);
    wait_ready(&rx, &dds);
    dds.send(Command::Goal(
        ActionKind::NavigateThroughPoses,
        vec![p(1.0, 0.0), p(2.0, 0.0), p(3.0, 0.0), p(4.0, 0.0)],
    ));
    wait_for(&rx, Duration::from_secs(10), "executing", |e| {
        matches!(
            e,
            Event::GoalStatus(ActionKind::NavigateThroughPoses, GoalStatusEnum::Executing)
        )
        .then_some(())
    });
    dds.send(Command::CancelAll);
    let seen = goal_events(
        &rx,
        ActionKind::NavigateThroughPoses,
        Duration::from_secs(10),
    );
    assert_eq!(seen.last().unwrap().1, GoalStatusEnum::Canceled, "{seen:?}");
    assert!(robot.state.lock().unwrap().cancel_requests >= 1);
}

#[test]
fn cyclone_service_mapping_roundtrip() {
    let (_robot, dds, rx) = start(65, RobotRmw::CycloneDds, Nav2Layout::Humble);
    wait_ready(&rx, &dds);
    dds.send(Command::Goal(ActionKind::NavigateToPose, vec![p(0.5, 0.5)]));
    let seen = goal_events(&rx, ActionKind::NavigateToPose, Duration::from_secs(10));
    assert_eq!(seen.last().unwrap().1, GoalStatusEnum::Succeeded);
}

#[test]
fn cmd_vel_single_topic_and_deadman() {
    let (robot, dds, rx) = start(66, RobotRmw::FastDds, Nav2Layout::Humble);
    wait_ready(&rx, &dds);

    // Keep sending like the GUI does for ~0.6 s.
    for _ in 0..6 {
        dds.send(Command::CmdVel {
            linear: 0.1,
            angular: 0.0,
        });
        std::thread::sleep(Duration::from_millis(100));
    }
    // Then go silent: the worker must stop the robot by itself.
    let silent_at = Instant::now();
    std::thread::sleep(Duration::from_millis(1200));

    let st = robot.state.lock().unwrap();
    assert!(
        st.cmd_vel
            .iter()
            .any(|(_, t)| (t.linear.x - 0.1).abs() < 1e-9),
        "no forward command received"
    );
    let (t_stop, last) = st.cmd_vel.last().copied().expect("cmd_vel");
    assert_eq!(last.linear.x, 0.0, "robot was left moving");
    let after = t_stop.saturating_duration_since(silent_at);
    assert!(
        after <= Duration::from_millis(900),
        "deadman too slow: {after:?}"
    );
    drop(st);
    drop(rx);
}

#[test]
fn initial_pose_is_sent_in_map_frame() {
    let (robot, dds, rx) = start(67, RobotRmw::FastDds, Nav2Layout::Humble);
    wait_ready(&rx, &dds);
    dds.send(Command::InitialPose(Pose2 {
        x: 1.25,
        y: -0.5,
        yaw: 1.0,
    }));
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        if let Some(ip) = robot.state.lock().unwrap().initial_poses.last() {
            assert_eq!(ip.header.frame_id, "map");
            assert!((ip.pose.pose.position.x - 1.25).abs() < 1e-9);
            assert!((ip.pose.pose.orientation.yaw() - 1.0).abs() < 1e-9);
            break;
        }
        assert!(Instant::now() < deadline, "initial pose never arrived");
        std::thread::sleep(Duration::from_millis(50));
    }
}

fn save_map(dds: &DdsHandle, rx: &Receiver<Event>, path: &str) -> Result<String, String> {
    dds.send(Command::SaveMap(path.into()));
    wait_for(rx, Duration::from_secs(20), "map saved", |e| match e {
        Event::MapSaved(r) => Some(r.clone().map_err(|t| t.to_string())),
        _ => None,
    })
}

#[test]
fn save_map_calls_robot_map_saver() {
    for (domain, rmw) in [(68, RobotRmw::FastDds), (69, RobotRmw::CycloneDds)] {
        let (robot, dds, rx) = start(domain, rmw, Nav2Layout::Humble);
        wait_ready(&rx, &dds);

        assert_eq!(
            save_map(&dds, &rx, "/home/ros2bot/lab"),
            Ok("/home/ros2bot/lab".into()),
            "{rmw:?}"
        );
        let err = save_map(&dds, &rx, "/readonly/lab").expect_err("robot reported failure");
        assert!(err.contains("map_saver"), "{err}");
        assert_eq!(
            robot.state.lock().unwrap().saved_maps,
            vec!["/home/ros2bot/lab".to_string(), "/readonly/lab".to_string()]
        );
    }
}
