//! A simulated Nav2 robot built on ros2-client, for testing the viewer
//! without hardware. Used by `tests/loopback.rs` and `examples/mock_robot.rs`.
//!
//! It publishes /map, /scan, /tf, /tf_static, footprint, /plan, /amcl_pose,
//! listens to /cmd_vel and /initialpose, and runs NavigateToPose,
//! FollowWaypoints and NavigateThroughPoses action servers.
//!
//! While FollowWaypoints runs, it also reports an *internal* NavigateToPose
//! goal that succeeds after each waypoint, like Nav2's waypoint follower does.
//! The viewer must not mistake that for the end of the whole mission.

#![allow(dead_code)]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use ros2_client::{
    ActionTypeName, Context, MessageTypeName, Name, Node, NodeName, NodeOptions, Publisher,
    QosProfile, ServiceMapping, ServiceTypeName,
    action::{ActionServer, ActionServerQosPolicies, SendGoalResponse},
    action_msgs::{
        CancelGoalResponse, CancelGoalResponseEnum, GoalId, GoalInfo, GoalStatus, GoalStatusArray,
        GoalStatusEnum,
    },
    builtin_interfaces::Time,
    qos::{Durability, History},
};
use serde::{Deserialize, Serialize};

use ros2_dds_viewer::msgs::*;

#[derive(Debug, Clone)]
pub struct MockConfig {
    pub domain_id: u16,
    pub mapping: ServiceMapping,
    /// Layout the FollowWaypoints server expects.
    pub nav2: Nav2Layout,
    /// Simulated time per waypoint.
    pub per_pose: Duration,
}

#[derive(Default, Debug)]
pub struct MockState {
    pub cmd_vel: Vec<(Instant, Twist)>,
    pub initial_poses: Vec<PoseWithCovarianceStamped>,
    pub follow_goals: Vec<usize>,
    pub cancel_requests: usize,
    /// map_url of every /map_saver/save_map request.
    pub saved_maps: Vec<String>,
    pub pose: (f64, f64, f64),
}

pub struct MockRobot {
    pub state: Arc<Mutex<MockState>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Drop for MockRobot {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// FollowWaypoints goal as the Iron/Jazzy server sees it.
#[derive(Debug, Clone, Serialize, Deserialize)]
struct JazzyFollowGoal {
    number_of_loops: u32,
    goal_index: u32,
    poses: Vec<PoseStamped>,
}
impl ros2_client::Message for JazzyFollowGoal {}

struct SimGoal {
    id: GoalId,
    accepted: Time,
    status: GoalStatusEnum,
    started: Instant,
    duration: Duration,
    targets: Vec<(f64, f64)>,
}

struct SimServer<G: ros2_client::Message + Clone + 'static> {
    srv: ActionServer<G, (), ()>,
    goals: Vec<SimGoal>,
    /// Goal ids not owned by this server that should appear in its status (internal goals).
    extra: Vec<(GoalId, Time, GoalStatusEnum)>,
}

impl<G: ros2_client::Message + Clone + 'static> SimServer<G> {
    fn publish_status(&self) {
        let mut list: Vec<GoalStatus> = self
            .goals
            .iter()
            .map(|g| GoalStatus {
                goal_info: GoalInfo {
                    goal_id: g.id,
                    stamp: g.accepted,
                },
                status: g.status,
            })
            .collect();
        list.extend(self.extra.iter().map(|(id, t, s)| GoalStatus {
            goal_info: GoalInfo {
                goal_id: *id,
                stamp: *t,
            },
            status: *s,
        }));
        let _ = self
            .srv
            .send_goal_statuses(GoalStatusArray { status_list: list });
    }

    /// Returns targets of newly accepted goals.
    fn step(
        &mut self,
        per_pose: Duration,
        targets_of: impl Fn(&G) -> Vec<(f64, f64)>,
        state: &Mutex<MockState>,
    ) -> bool {
        let mut changed = false;
        while let Ok(Some((req_id, req))) = self.srv.receive_goal() {
            let accepted = Time::now();
            let _ = self.srv.send_goal_response(
                req_id,
                SendGoalResponse {
                    accepted: true,
                    stamp: accepted,
                },
            );
            let targets = targets_of(&req.goal);
            // Preempt older goals, like Nav2.
            for g in &mut self.goals {
                if g.status == GoalStatusEnum::Executing {
                    g.status = GoalStatusEnum::Aborted;
                }
            }
            self.goals.push(SimGoal {
                id: req.goal_id,
                accepted,
                status: GoalStatusEnum::Executing,
                started: Instant::now(),
                duration: per_pose * targets.len().max(1) as u32,
                targets,
            });
            changed = true;
        }
        while let Ok(Some((req_id, _req))) = self.srv.receive_cancel_request() {
            state.lock().unwrap().cancel_requests += 1;
            let mut canceling = Vec::new();
            for g in &mut self.goals {
                if g.status == GoalStatusEnum::Executing {
                    g.status = GoalStatusEnum::Canceled;
                    canceling.push(GoalInfo {
                        goal_id: g.id,
                        stamp: g.accepted,
                    });
                }
            }
            let _ = self.srv.send_cancel_response(
                req_id,
                CancelGoalResponse {
                    return_code: CancelGoalResponseEnum::None,
                    goals_canceling: canceling,
                },
            );
            changed = true;
        }
        while let Ok(Some(_)) = self.srv.receive_result_request() {}
        for g in &mut self.goals {
            if g.status == GoalStatusEnum::Executing && g.started.elapsed() >= g.duration {
                g.status = GoalStatusEnum::Succeeded;
                changed = true;
            }
        }
        changed
    }

    fn executing(&self) -> Option<&SimGoal> {
        self.goals
            .iter()
            .find(|g| g.status == GoalStatusEnum::Executing)
    }
}

fn qos_reliable(depth: usize) -> QosProfile {
    QosProfile::publisher_default().history(History::KeepLast { depth })
}
fn qos_latched(depth: usize) -> QosProfile {
    qos_reliable(depth).durability(Durability::TransientLocal)
}
fn qos_best_effort(depth: usize) -> QosProfile {
    QosProfile::subscription_default().history(History::KeepLast { depth })
}

fn pub_<M: Serialize>(
    n: &mut Node,
    ns: &str,
    base: &str,
    pkg: &str,
    ty: &str,
    q: QosProfile,
) -> Publisher<M> {
    let t = n
        .create_topic(
            &Name::new(ns, base).unwrap(),
            MessageTypeName::new(pkg, ty),
            &q,
        )
        .unwrap();
    n.create_publisher(&t, Some(q)).unwrap()
}

fn server<G: ros2_client::Message + Clone + 'static>(
    n: &mut Node,
    mapping: ServiceMapping,
    name: &str,
    ty: &str,
) -> SimServer<G> {
    let q = ActionServerQosPolicies {
        goal_service: qos_reliable(10),
        result_service: qos_reliable(10),
        cancel_service: qos_reliable(10),
        feedback_publisher: qos_reliable(10),
        status_publisher: qos_latched(1),
    };
    let srv = n
        .create_action_server::<G, (), ()>(
            mapping,
            &Name::new("/", name).unwrap(),
            &ActionTypeName::new("nav2_msgs", ty),
            q,
        )
        .unwrap();
    SimServer {
        srv,
        goals: Vec::new(),
        extra: Vec::new(),
    }
}

/// Nav2-style inflated costmap of `map`: 100 on obstacles, fading to 0 over 0.5 m.
fn inflate(map: &OccupancyGrid) -> OccupancyGrid {
    let (w, h) = (map.info.width as i32, map.info.height as i32);
    let r = 10i32;
    let mut data = vec![0i8; map.data.len()];
    for y in 0..h {
        for x in 0..w {
            let mut best = f64::MAX;
            for dy in -r..=r {
                for dx in -r..=r {
                    let (nx, ny) = (x + dx, y + dy);
                    if nx >= 0
                        && ny >= 0
                        && nx < w
                        && ny < h
                        && map.data[(ny * w + nx) as usize] >= 50
                    {
                        best = best.min(((dx * dx + dy * dy) as f64).sqrt());
                    }
                }
            }
            data[(y * w + x) as usize] = if best == 0.0 {
                100
            } else if best <= r as f64 {
                (99.0 * (1.0 - best / (r as f64 + 1.0))) as i8
            } else {
                0
            };
        }
    }
    OccupancyGrid {
        header: Header::now("map"),
        info: map.info.clone(),
        data,
    }
}

/// 3 m x 3 m window of the global costmap around (x, y), in `odom`.
fn local_window(global: &OccupancyGrid, x: f64, y: f64) -> OccupancyGrid {
    let res = global.info.resolution as f64;
    let n = (3.0 / res) as i32;
    let (ox, oy) = (
        ((x - 1.5) / res).round() * res,
        ((y - 1.5) / res).round() * res,
    );
    let (gw, gh) = (global.info.width as i32, global.info.height as i32);
    let (g0x, g0y) = (global.info.origin.position.x, global.info.origin.position.y);
    let mut data = vec![0i8; (n * n) as usize];
    for j in 0..n {
        for i in 0..n {
            let gx = ((ox + (i as f64 + 0.5) * res - g0x) / res).floor() as i32;
            let gy = ((oy + (j as f64 + 0.5) * res - g0y) / res).floor() as i32;
            if gx >= 0 && gy >= 0 && gx < gw && gy < gh {
                data[(j * n + i) as usize] = global.data[(gy * gw + gx) as usize];
            }
        }
    }
    let mut info = global.info.clone();
    info.width = n as u32;
    info.height = n as u32;
    info.origin = Pose::planar(ox, oy, 0.0);
    OccupancyGrid {
        header: Header::now("odom"),
        info,
        data,
    }
}

fn demo_map() -> OccupancyGrid {
    let (w, h) = (240u32, 160u32);
    let mut data = vec![0i8; (w * h) as usize];
    for y in 0..h {
        for x in 0..w {
            let border = x < 2 || y < 2 || x >= w - 2 || y >= h - 2;
            let pillar = (100..110).contains(&x) && (40..120).contains(&y);
            let unknown = x > 200 && y > 120;
            data[(y * w + x) as usize] = if border || pillar {
                100
            } else if unknown {
                -1
            } else {
                0
            };
        }
    }
    OccupancyGrid {
        header: Header::now("map"),
        info: MapMetaData {
            map_load_time: Time::now(),
            resolution: 0.05,
            width: w,
            height: h,
            origin: Pose::planar(-2.0, -2.0, 0.0),
        },
        data,
    }
}

fn tf(parent: &str, child: &str, x: f64, y: f64, yaw: f64) -> TransformStamped {
    let q = Quaternion::from_yaw(yaw);
    TransformStamped {
        header: Header::now(parent),
        child_frame_id: child.into(),
        transform: Transform {
            translation: Vector3 { x, y, z: 0.0 },
            rotation: q,
        },
    }
}

impl MockRobot {
    pub fn start(cfg: MockConfig) -> MockRobot {
        let state = Arc::new(Mutex::new(MockState::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let (s2, st2) = (state.clone(), stop.clone());
        let thread = std::thread::spawn(move || run(cfg, s2, st2));
        MockRobot {
            state,
            stop,
            thread: Some(thread),
        }
    }
}

fn run(cfg: MockConfig, state: Arc<Mutex<MockState>>, stop: Arc<AtomicBool>) {
    let dp = ros2_dds_viewer::dds::build_participant(cfg.domain_id, None).unwrap();
    let ctx = Context::from_domain_participant(dp).unwrap();
    let mut node = ctx
        .new_node(
            NodeName::new("/", "mock_robot").unwrap(),
            NodeOptions::new().enable_rosout(false),
        )
        .unwrap();
    let n = &mut node;

    let map_pub: Publisher<OccupancyGrid> =
        pub_(n, "/", "map", "nav_msgs", "OccupancyGrid", qos_latched(1));
    let scan_pub: Publisher<LaserScan> = pub_(
        n,
        "/",
        "scan",
        "sensor_msgs",
        "LaserScan",
        qos_best_effort(5),
    );
    let tf_pub: Publisher<TFMessage> =
        pub_(n, "/", "tf", "tf2_msgs", "TFMessage", qos_reliable(100));
    let tf_static_pub: Publisher<TFMessage> = pub_(
        n,
        "/",
        "tf_static",
        "tf2_msgs",
        "TFMessage",
        qos_latched(10),
    );
    let fp_pub: Publisher<PolygonStamped> = pub_(
        n,
        "/local_costmap",
        "published_footprint",
        "geometry_msgs",
        "PolygonStamped",
        qos_reliable(1),
    );
    let gcost_pub: Publisher<OccupancyGrid> = pub_(
        n,
        "/global_costmap",
        "costmap",
        "nav_msgs",
        "OccupancyGrid",
        qos_latched(1),
    );
    let lcost_pub: Publisher<OccupancyGrid> = pub_(
        n,
        "/local_costmap",
        "costmap",
        "nav_msgs",
        "OccupancyGrid",
        qos_reliable(1),
    );
    let plan_pub: Publisher<Path> = pub_(n, "/", "plan", "nav_msgs", "Path", qos_reliable(1));
    let amcl_pub: Publisher<PoseWithCovarianceStamped> = pub_(
        n,
        "/",
        "amcl_pose",
        "geometry_msgs",
        "PoseWithCovarianceStamped",
        qos_latched(1),
    );

    let cmd_q = qos_reliable(10);
    let cmd_t = n
        .create_topic(
            &Name::new("/", "cmd_vel").unwrap(),
            MessageTypeName::new("geometry_msgs", "Twist"),
            &cmd_q,
        )
        .unwrap();
    let cmd_sub = n.create_subscription::<Twist>(&cmd_t, Some(cmd_q)).unwrap();
    let ip_q = qos_reliable(10);
    let ip_t = n
        .create_topic(
            &Name::new("/", "initialpose").unwrap(),
            MessageTypeName::new("geometry_msgs", "PoseWithCovarianceStamped"),
            &ip_q,
        )
        .unwrap();
    let ip_sub = n
        .create_subscription::<PoseWithCovarianceStamped>(&ip_t, Some(ip_q))
        .unwrap();

    // Nav2 map_saver: succeeds unless the path contains "readonly".
    let map_saver = n
        .create_server::<SaveMapRequest, SaveMapResponse>(
            cfg.mapping,
            &Name::new("/map_saver", "save_map").unwrap(),
            &ServiceTypeName::new("nav2_msgs", "SaveMap"),
            qos_reliable(10),
            qos_reliable(10),
        )
        .unwrap();

    let mut nav: SimServer<NavigateToPoseGoal> =
        server(n, cfg.mapping, "navigate_to_pose", "NavigateToPose");
    let mut through: SimServer<NavigateThroughPosesGoal> = server(
        n,
        cfg.mapping,
        "navigate_through_poses",
        "NavigateThroughPoses",
    );
    enum Follow {
        Humble(SimServer<FollowWaypointsGoal>),
        Jazzy(SimServer<JazzyFollowGoal>),
    }
    let mut follow = match cfg.nav2 {
        Nav2Layout::Humble => Follow::Humble(server(
            n,
            cfg.mapping,
            "follow_waypoints",
            "FollowWaypoints",
        )),
        Nav2Layout::Jazzy => Follow::Jazzy(server(
            n,
            cfg.mapping,
            "follow_waypoints",
            "FollowWaypoints",
        )),
    };

    let _ = tf_static_pub.publish(TFMessage {
        transforms: vec![tf("base_link", "base_scan", 0.1, 0.0, 0.0)],
    });
    let map = demo_map();
    let global_cost = inflate(&map);
    let _ = map_pub.publish(map);
    let _ = gcost_pub.publish(global_cost.clone());

    let (mut x, mut y, mut yaw) = (0.0f64, 0.0f64, 0.0f64);
    let mut twist = Twist::default();
    let mut last = Instant::now();
    let mut last_slow = Instant::now() - Duration::from_secs(1);
    let mut internal_reported = 0usize;
    let mut follow_started: Option<(Instant, usize)> = None;

    let pose_targets = |p: &[PoseStamped]| {
        p.iter()
            .map(|s| (s.pose.position.x, s.pose.position.y))
            .collect::<Vec<_>>()
    };

    while !stop.load(Ordering::SeqCst) {
        let dt = last.elapsed().as_secs_f64();
        last = Instant::now();

        while let Ok(Some((t, _))) = cmd_sub.take() {
            state.lock().unwrap().cmd_vel.push((Instant::now(), t));
            twist = t;
        }
        while let Ok(Some((p, _))) = ip_sub.take() {
            x = p.pose.pose.position.x;
            y = p.pose.pose.position.y;
            yaw = p.pose.pose.orientation.yaw();
            state.lock().unwrap().initial_poses.push(p);
        }
        while let Ok(Some((req_id, req))) = map_saver.receive_request() {
            let ok = !req.map_url.contains("readonly");
            state.lock().unwrap().saved_maps.push(req.map_url);
            let _ = map_saver.send_response(req_id, SaveMapResponse { result: ok });
        }

        let per = cfg.per_pose;
        if nav.step(
            per,
            |g| vec![(g.pose.pose.position.x, g.pose.pose.position.y)],
            &state,
        ) {
            nav.publish_status();
        }
        if through.step(per, |g| pose_targets(&g.poses), &state) {
            through.publish_status();
        }
        let follow_changed = match &mut follow {
            Follow::Humble(s) => {
                let c = s.step(per, |g| pose_targets(&g.poses), &state);
                if c {
                    s.publish_status();
                }
                c
            }
            Follow::Jazzy(s) => {
                let c = s.step(per, |g| pose_targets(&g.poses), &state);
                if c {
                    s.publish_status();
                }
                c
            }
        };
        let follow_exec = match &follow {
            Follow::Humble(s) => s.executing().map(|g| (g.started, g.targets.clone())),
            Follow::Jazzy(s) => s.executing().map(|g| (g.started, g.targets.clone())),
        };
        if follow_changed
            && let Some((started, targets)) = &follow_exec
            && follow_started.is_none_or(|(s, _)| s != *started)
        {
            follow_started = Some((*started, targets.len()));
            internal_reported = 0;
            state.lock().unwrap().follow_goals.push(targets.len());
        }
        // Internal NavigateToPose goals of the waypoint follower: one per
        // finished waypoint, reported SUCCEEDED on /navigate_to_pose.
        if let (Some((started, _)), Some(_)) = (follow_started, &follow_exec) {
            let done = (started.elapsed().as_secs_f64() / per.as_secs_f64()) as usize;
            while internal_reported < done {
                internal_reported += 1;
                nav.extra
                    .push((GoalId::new_random(), Time::now(), GoalStatusEnum::Succeeded));
                nav.publish_status();
            }
        }

        // Motion: follow cmd_vel, or glide toward the active goal.
        let target = nav
            .executing()
            .map(|g| g.targets.clone())
            .or_else(|| through.executing().map(|g| g.targets.clone()))
            .or(follow_exec.as_ref().map(|f| f.1.clone()));
        if let Some(ts) = &target {
            if let Some(&(tx, ty)) = ts.last() {
                let (dx, dy) = (tx - x, ty - y);
                let d = dx.hypot(dy);
                if d > 0.02 {
                    yaw = dy.atan2(dx);
                    let step = (0.5 * dt).min(d);
                    x += step * yaw.cos();
                    y += step * yaw.sin();
                }
            }
        } else {
            yaw += twist.angular.z * dt;
            x += twist.linear.x * dt * yaw.cos();
            y += twist.linear.x * dt * yaw.sin();
        }
        state.lock().unwrap().pose = (x, y, yaw);

        let _ = tf_pub.publish(TFMessage {
            transforms: vec![
                tf("map", "odom", 0.0, 0.0, 0.0),
                tf("odom", "base_link", x, y, yaw),
            ],
        });

        if last_slow.elapsed() >= Duration::from_millis(100) {
            last_slow = Instant::now();
            // 360° scan against the map border (rough), in base_scan.
            let n_rays = 360;
            let ranges = (0..n_rays)
                .map(|i| {
                    let a = yaw + (i as f64).to_radians();
                    let (c, s) = (a.cos(), a.sin());
                    let tx = if c > 1e-6 {
                        (9.9 - x) / c
                    } else if c < -1e-6 {
                        (-1.9 - x) / c
                    } else {
                        f64::MAX
                    };
                    let ty = if s > 1e-6 {
                        (5.9 - y) / s
                    } else if s < -1e-6 {
                        (-1.9 - y) / s
                    } else {
                        f64::MAX
                    };
                    tx.min(ty).min(12.0) as f32
                })
                .collect();
            let _ = scan_pub.publish(LaserScan {
                header: Header::now("base_scan"),
                angle_min: 0.0,
                angle_max: std::f32::consts::TAU,
                angle_increment: 1f32.to_radians(),
                time_increment: 0.0,
                scan_time: 0.1,
                range_min: 0.1,
                range_max: 12.0,
                ranges,
                intensities: vec![],
            });
            let fp = [(-0.15, -0.12), (0.15, -0.12), (0.15, 0.12), (-0.15, 0.12)];
            let _ = fp_pub.publish(PolygonStamped {
                header: Header::now("base_link"),
                polygon: Polygon {
                    points: fp
                        .iter()
                        .map(|&(px, py)| Point32 {
                            x: px,
                            y: py,
                            z: 0.0,
                        })
                        .collect(),
                },
            });
            if let Some(ts) = &target {
                let mut poses = vec![PoseStamped {
                    header: Header::now("map"),
                    pose: Pose::planar(x, y, 0.0),
                }];
                poses.extend(ts.iter().map(|&(tx, ty)| PoseStamped {
                    header: Header::now("map"),
                    pose: Pose::planar(tx, ty, 0.0),
                }));
                let _ = plan_pub.publish(Path {
                    header: Header::now("map"),
                    poses,
                });
            }
            let _ = lcost_pub.publish(local_window(&global_cost, x, y));
            let mut cov = [0.0; 36];
            cov[0] = 0.05;
            let _ = amcl_pub.publish(PoseWithCovarianceStamped {
                header: Header::now("map"),
                pose: PoseWithCovariance {
                    pose: Pose::planar(x, y, yaw),
                    covariance: cov,
                },
            });
        }

        std::thread::sleep(Duration::from_millis(20));
    }
}
