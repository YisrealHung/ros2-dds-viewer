//! DDS worker thread.
//!
//! Owns every ROS 2 entity. The GUI talks to it only through a command
//! channel; it reports back through an event channel, so no GUI object is
//! ever touched from this thread (the PyQt version did that and could crash).
//!
//! Fixes compared to the Python versions:
//! * actions go through a real ROS 2 action client (correct service request
//!   headers for both Fast DDS and Cyclone DDS robots), instead of raw writes;
//! * goal status is matched by *our* goal id, so FollowWaypoints no longer
//!   reports "all done" when the first internal NavigateToPose finishes;
//! * status codes follow action_msgs: 5 = CANCELED, 6 = ABORTED;
//! * the goal is sent once (the action), not also on /goal_pose;
//! * /cmd_vel is written by one reliable writer (it also matches best-effort
//!   readers), not six writers on three topics;
//! * a deadman stops the robot if teleop commands stop arriving;
//! * readers wake the thread through mio instead of a 2 ms busy loop.

use std::collections::HashSet;
use std::net::IpAddr;
use std::sync::{Arc, RwLock};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use anyhow::{Context as _, Result};
use crossbeam_channel::{Receiver, Sender};
use mio::{Events, Interest, Poll, Token, Waker};
use ros2_client::{
    ActionTypeName, Context, MessageTypeName, Name, Node, NodeName, NodeOptions, Publisher,
    QosProfile, RmwRequestId, ServiceMapping, ServiceTypeName, Subscription,
    action::{ActionClient, ActionClientQosPolicies},
    action_msgs::{GoalId, GoalStatusEnum},
    qos::{Durability, History},
    service::Client,
};
use serde::de::DeserializeOwned;

use crate::colors::{MapLayer, grid_to_rgba};
use crate::i18n::Text;
use crate::msgs::*;
use crate::tf::{Iso3, TfTree};
use crate::txt;

// ── Public API ──────────────────────────────────────────────────────────────

/// Which RMW the robot runs; decides the service request/reply mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RobotRmw {
    FastDds,
    CycloneDds,
}

impl RobotRmw {
    fn mapping(self) -> ServiceMapping {
        match self {
            RobotRmw::FastDds => ServiceMapping::Enhanced,
            RobotRmw::CycloneDds => ServiceMapping::Cyclone,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ConnectConfig {
    pub domain_id: u16,
    /// `None` = all interfaces.
    pub interface: Option<IpAddr>,
    pub rmw: RobotRmw,
    pub nav2: Nav2Layout,
    pub twist_stamped: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActionKind {
    NavigateToPose,
    FollowWaypoints,
    NavigateThroughPoses,
}

impl ActionKind {
    pub fn label(self) -> &'static str {
        match self {
            ActionKind::NavigateToPose => "🎯 Nav2 Goal",
            ActionKind::FollowWaypoints => "🚩 Waypoint Following",
            ActionKind::NavigateThroughPoses => "🚀 Nav Through Poses",
        }
    }
}

/// A planar pose in the map frame.
#[derive(Debug, Clone, Copy)]
pub struct Pose2 {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Debug)]
pub enum Command {
    InitialPose(Pose2),
    Goal(ActionKind, Vec<Pose2>),
    CancelAll,
    CmdVel {
        linear: f64,
        angular: f64,
    },
    /// Ask Nav2 map_saver on the robot to write `<path>.yaml` + `.pgm`.
    SaveMap(String),
    Shutdown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogLevel {
    Info,
    Success,
    Warn,
    Error,
}

pub struct GridMap {
    pub layer: MapLayer,
    pub frame_id: String,
    pub resolution: f32,
    pub width: u32,
    pub height: u32,
    /// Pose of cell (0,0)'s corner in `frame_id`.
    pub origin: Iso3,
    /// Unmultiplied RGBA, row 0 = lowest y.
    pub rgba: Vec<u8>,
}

pub struct MapPatch {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

pub enum Event {
    Connected,
    Disconnected(Text),
    Log(LogLevel, Text),
    Map(Arc<GridMap>),
    StaticMapPatch(MapPatch),
    Scan {
        frame: String,
        points: Vec<[f32; 2]>,
    },
    Footprint {
        frame: String,
        points: Vec<[f32; 2]>,
    },
    Path {
        topic: &'static str,
        frame: String,
        points: Vec<[f32; 2]>,
    },
    AmclPose(Pose2),
    GoalAccepted(ActionKind),
    GoalRejected(ActionKind, Text),
    GoalStatus(ActionKind, GoalStatusEnum),
    /// Ok(path on the robot, without extension) or Err(reason).
    MapSaved(Result<String, Text>),
}

pub struct DdsHandle {
    tx: Sender<Command>,
    waker: Arc<Waker>,
    thread: Option<JoinHandle<()>>,
    pub tf: Arc<RwLock<TfTree>>,
}

impl DdsHandle {
    pub fn connect(
        cfg: ConnectConfig,
        events: Sender<Event>,
        repaint: egui::Context,
    ) -> Result<Self> {
        let poll = Poll::new().context("mio poll")?;
        let waker = Arc::new(Waker::new(poll.registry(), WAKE).context("mio waker")?);
        let (tx, rx) = crossbeam_channel::unbounded();
        let tf = Arc::new(RwLock::new(TfTree::default()));
        let tf2 = tf.clone();
        let thread = std::thread::Builder::new()
            .name("dds-worker".into())
            .spawn(move || {
                let notify = Notifier {
                    tx: events,
                    ctx: repaint,
                };
                match Worker::new(&cfg, tf2, notify.clone()) {
                    Ok(mut w) => {
                        notify.send(Event::Connected);
                        w.run(poll, rx);
                        notify.send(Event::Disconnected(txt!(
                            "已中斷 DDS 連線",
                            "DDS connection closed"
                        )));
                    }
                    Err(e) => notify.send(Event::Disconnected(txt!(
                        "DDS 初始化失敗：{e:#}",
                        "DDS failed to start: {e:#}"
                    ))),
                }
            })
            .context("spawn dds thread")?;
        Ok(DdsHandle {
            tx,
            waker,
            thread: Some(thread),
            tf,
        })
    }

    pub fn send(&self, cmd: Command) {
        if self.tx.send(cmd).is_ok() {
            let _ = self.waker.wake();
        }
    }
}

impl Drop for DdsHandle {
    fn drop(&mut self) {
        self.send(Command::Shutdown);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Local IPv4 interfaces DDS can actually use.
///
/// Disconnected adapters on Windows keep a *tentative* 169.254.x.x address
/// that cannot be bound; RustDDS fails to start if it tries to use one, so
/// every candidate is test-bound first.
pub fn usable_interfaces() -> Vec<(IpAddr, String)> {
    let Ok(list) = if_addrs::get_if_addrs() else {
        return Vec::new();
    };
    let mut out: Vec<(IpAddr, String)> = Vec::new();
    for i in list {
        let ip = i.ip();
        if !ip.is_ipv4() || ip.is_loopback() || out.iter().any(|(o, _)| *o == ip) {
            continue;
        }
        if std::net::UdpSocket::bind((ip, 0)).is_ok() {
            out.push((ip, i.name.clone()));
        }
    }
    out
}

/// Build the participant on the chosen interface, or on every usable one.
pub fn build_participant(
    domain_id: u16,
    interface: Option<IpAddr>,
) -> Result<rustdds::DomainParticipant> {
    let nets: Vec<IpAddr> = match interface {
        Some(ip) => vec![ip],
        None => usable_interfaces().into_iter().map(|(ip, _)| ip).collect(),
    };
    let mut builder = rustdds::DomainParticipantBuilder::new(domain_id);
    if !nets.is_empty() {
        builder = builder.with_only_networks(nets);
    }
    builder.build().context("DomainParticipant")
}

// ── Worker internals ────────────────────────────────────────────────────────

const WAKE: Token = Token(usize::MAX);
/// Stop the robot if no teleop command arrives within this time.
const DEADMAN: Duration = Duration::from_millis(400);
const GOAL_RESPONSE_TIMEOUT: Duration = Duration::from_secs(5);
/// map_saver waits up to 5 s for /map (Nav2 default), then writes the files.
const SAVE_MAP_TIMEOUT: Duration = Duration::from_secs(15);

#[derive(Clone)]
struct Notifier {
    tx: Sender<Event>,
    ctx: egui::Context,
}

impl Notifier {
    fn send(&self, e: Event) {
        if self.tx.send(e).is_ok() {
            self.ctx.request_repaint();
        }
    }
    fn log(&self, level: LogLevel, msg: Text) {
        self.send(Event::Log(level, msg));
    }
}

fn qos_best_effort(depth: usize) -> QosProfile {
    QosProfile::subscription_default().history(History::KeepLast { depth })
}
fn qos_reliable(depth: usize) -> QosProfile {
    QosProfile::publisher_default().history(History::KeepLast { depth })
}
fn qos_latched(depth: usize) -> QosProfile {
    qos_reliable(depth).durability(Durability::TransientLocal)
}

fn name(full: &str) -> Result<Name> {
    let (ns, base) = match full.rfind('/') {
        Some(0) | None => ("/", full.trim_start_matches('/')),
        Some(i) => (&full[..i], &full[i + 1..]),
    };
    Name::new(ns, base).map_err(|e| anyhow::anyhow!("bad ROS name {full}: {e:?}"))
}

fn subscribe<M: 'static>(
    node: &mut Node,
    topic: &str,
    pkg: &str,
    ty: &str,
    qos: QosProfile,
) -> Result<Subscription<M>> {
    let t = node
        .create_topic(&name(topic)?, MessageTypeName::new(pkg, ty), &qos)
        .with_context(|| format!("topic {topic}"))?;
    node.create_subscription::<M>(&t, Some(qos))
        .with_context(|| format!("subscribe {topic}"))
}

fn publish_to<M: serde::Serialize>(
    node: &mut Node,
    topic: &str,
    pkg: &str,
    ty: &str,
    qos: QosProfile,
) -> Result<Publisher<M>> {
    let t = node
        .create_topic(&name(topic)?, MessageTypeName::new(pkg, ty), &qos)
        .with_context(|| format!("topic {topic}"))?;
    node.create_publisher::<M>(&t, Some(qos))
        .with_context(|| format!("publish {topic}"))
}

/// Take every pending sample. Errors (e.g. a message layout we cannot
/// parse) are reported once per topic and otherwise skipped.
fn drain<M: 'static + DeserializeOwned>(
    sub: &Subscription<M>,
    topic: &str,
    bad: &mut HashSet<String>,
    notify: &Notifier,
    mut f: impl FnMut(M),
) {
    loop {
        match sub.take() {
            Ok(Some((m, _info))) => f(m),
            Ok(None) => break,
            Err(e) => {
                if bad.insert(topic.to_owned()) {
                    notify.log(
                        LogLevel::Warn,
                        txt!(
                            "{topic} 解析失敗（訊息格式不符？）：{e:?}",
                            "{topic}: cannot decode (message type mismatch?): {e:?}"
                        ),
                    );
                }
                break;
            }
        }
    }
}

/// A grid topic read through two readers: a latched one (gets the last map
/// from transient-local publishers that started earlier) and a best-effort
/// one (matches any publisher). Duplicates are dropped by stamp.
struct GridTopic {
    topic: &'static str,
    layer: MapLayer,
    latched: Subscription<OccupancyGrid>,
    any: Subscription<OccupancyGrid>,
    last_stamp: Option<(Time, u32, u32)>,
}

type NavClient = ActionClient<NavigateToPoseGoal, (), ()>;
type FollowClient = ActionClient<FollowWaypointsGoal, (), ()>;
type ThroughClient = ActionClient<NavigateThroughPosesGoal, (), ()>;

enum CmdVelPub {
    Plain(Publisher<Twist>),
    Stamped(Publisher<TwistStamped>),
}

struct ActiveGoal {
    kind: ActionKind,
    goal_id: GoalId,
    req_id: RmwRequestId,
    accepted: bool,
    sent_at: Instant,
    last_status: Option<GoalStatusEnum>,
}

struct Worker {
    notify: Notifier,
    tf: Arc<RwLock<TfTree>>,
    node: Node,
    nav2: Nav2Layout,

    scan: Subscription<LaserScan>,
    grids: Vec<GridTopic>,
    map_updates: Subscription<OccupancyGridUpdate>,
    footprints: Vec<(&'static str, Subscription<PolygonStamped>)>,
    paths: Vec<(&'static str, Subscription<Path>)>,
    amcl: Subscription<PoseWithCovarianceStamped>,
    tf_sub: Subscription<TFMessage>,
    tf_static: Subscription<TFMessage>,

    nav_client: NavClient,
    follow_client: FollowClient,
    through_client: ThroughClient,
    map_saver: Client<SaveMapRequest, SaveMapResponse>,
    pending_save: Option<(RmwRequestId, String, Instant)>,

    initialpose: Publisher<PoseWithCovarianceStamped>,
    cmd_vel: CmdVelPub,

    static_map: Option<(u32, u32, Vec<i8>)>,
    local_fp_seen: Option<Instant>,
    seen: HashSet<&'static str>,
    bad: HashSet<String>,
    active_goal: Option<ActiveGoal>,
    last_cmd_vel: Option<Instant>,
    moving: bool,
}

impl Worker {
    fn new(cfg: &ConnectConfig, tf: Arc<RwLock<TfTree>>, notify: Notifier) -> Result<Self> {
        let dp = build_participant(cfg.domain_id, cfg.interface)?;
        let context = Context::from_domain_participant(dp).context("ROS context")?;
        let mut node = context
            .new_node(
                NodeName::new("/", "ros2_dds_viewer").map_err(|e| anyhow::anyhow!("{e:?}"))?,
                NodeOptions::new().enable_rosout(false),
            )
            .context("ROS node")?;

        // The spinner answers ROS graph/parameter queries (`ros2 node list`).
        let spinner = node.spinner().context("spinner")?;
        std::thread::Builder::new()
            .name("ros-spinner".into())
            .spawn(move || {
                let _ = smol::block_on(spinner.spin());
            })?;

        let n = &mut node;
        let grid = |n: &mut Node, topic: &'static str, layer: MapLayer| -> Result<GridTopic> {
            Ok(GridTopic {
                topic,
                layer,
                latched: subscribe(n, topic, "nav_msgs", "OccupancyGrid", qos_latched(1))?,
                any: subscribe(n, topic, "nav_msgs", "OccupancyGrid", qos_best_effort(1))?,
                last_stamp: None,
            })
        };
        let grids = vec![
            grid(n, "/map", MapLayer::Static)?,
            grid(n, "/global_costmap/costmap", MapLayer::GlobalCostmap)?,
            grid(n, "/local_costmap/costmap", MapLayer::LocalCostmap)?,
        ];

        let mut footprints = Vec::new();
        for t in [
            "/local_costmap/published_footprint",
            "/global_costmap/published_footprint",
        ] {
            footprints.push((
                t,
                subscribe(n, t, "geometry_msgs", "PolygonStamped", qos_best_effort(1))?,
            ));
        }
        let mut paths = Vec::new();
        for t in ["/plan", "/received_global_plan", "/path"] {
            paths.push((t, subscribe(n, t, "nav_msgs", "Path", qos_best_effort(1))?));
        }

        let action_qos = || ActionClientQosPolicies {
            goal_service: qos_reliable(10),
            result_service: qos_reliable(10),
            cancel_service: qos_reliable(10),
            feedback_subscription: qos_best_effort(10),
            status_subscription: qos_latched(1),
        };
        let mapping = cfg.rmw.mapping();
        let nav_client = n
            .create_action_client(
                mapping,
                &name("/navigate_to_pose")?,
                &ActionTypeName::new("nav2_msgs", "NavigateToPose"),
                action_qos(),
            )
            .context("action client /navigate_to_pose")?;
        let follow_client = n
            .create_action_client(
                mapping,
                &name("/follow_waypoints")?,
                &ActionTypeName::new("nav2_msgs", "FollowWaypoints"),
                action_qos(),
            )
            .context("action client /follow_waypoints")?;
        let through_client = n
            .create_action_client(
                mapping,
                &name("/navigate_through_poses")?,
                &ActionTypeName::new("nav2_msgs", "NavigateThroughPoses"),
                action_qos(),
            )
            .context("action client /navigate_through_poses")?;

        let cmd_vel = if cfg.twist_stamped {
            CmdVelPub::Stamped(publish_to(
                n,
                "/cmd_vel",
                "geometry_msgs",
                "TwistStamped",
                qos_reliable(1),
            )?)
        } else {
            CmdVelPub::Plain(publish_to(
                n,
                "/cmd_vel",
                "geometry_msgs",
                "Twist",
                qos_reliable(1),
            )?)
        };

        let map_saver = n
            .create_client::<SaveMapRequest, SaveMapResponse>(
                cfg.rmw.mapping(),
                &name("/map_saver/save_map")?,
                &ServiceTypeName::new("nav2_msgs", "SaveMap"),
                qos_reliable(10),
                qos_reliable(10),
            )
            .context("/map_saver/save_map client")?;

        let worker = Worker {
            scan: subscribe(n, "/scan", "sensor_msgs", "LaserScan", qos_best_effort(5))?,
            map_updates: subscribe(
                n,
                "/map_updates",
                "map_msgs",
                "OccupancyGridUpdate",
                qos_best_effort(20),
            )?,
            amcl: subscribe(
                n,
                "/amcl_pose",
                "geometry_msgs",
                "PoseWithCovarianceStamped",
                qos_best_effort(1),
            )?,
            tf_sub: subscribe(n, "/tf", "tf2_msgs", "TFMessage", qos_best_effort(100))?,
            tf_static: subscribe(n, "/tf_static", "tf2_msgs", "TFMessage", qos_latched(100))?,
            initialpose: publish_to(
                n,
                "/initialpose",
                "geometry_msgs",
                "PoseWithCovarianceStamped",
                qos_reliable(1),
            )?,
            grids,
            footprints,
            paths,
            nav_client,
            follow_client,
            through_client,
            map_saver,
            pending_save: None,
            cmd_vel,
            notify: notify.clone(),
            tf,
            node,
            nav2: cfg.nav2,
            static_map: None,
            local_fp_seen: None,
            seen: HashSet::new(),
            bad: HashSet::new(),
            active_goal: None,
            last_cmd_vel: None,
            moving: false,
        };
        let (domain, rmw, nav2) = (cfg.domain_id, cfg.rmw, cfg.nav2);
        let iface = cfg.interface.map(|i| i.to_string());
        let zh_iface = iface.clone().unwrap_or_else(|| "全部".into());
        let en_iface = iface.unwrap_or_else(|| "all".into());
        notify.log(
            LogLevel::Success,
            Text {
                zh: format!(
                    "DDS 已啟動：Domain {domain}，網卡 {zh_iface}，機器人 RMW {rmw:?}，Nav2 {nav2:?}"
                ),
                en: format!(
                    "DDS started: domain {domain}, interface {en_iface}, robot RMW {rmw:?}, Nav2 {nav2:?}"
                ),
            },
        );
        Ok(worker)
    }

    fn register_all(&mut self, poll: &Poll) {
        let reg = poll.registry();
        let mut tok = 0usize;
        let mut add = |s: &mut dyn mio::event::Source| {
            let _ = reg.register(s, Token(tok), Interest::READABLE);
            tok += 1;
        };
        add(&mut self.scan);
        add(&mut self.map_updates);
        add(&mut self.amcl);
        add(&mut self.tf_sub);
        add(&mut self.tf_static);
        for g in &mut self.grids {
            add(&mut g.latched);
            add(&mut g.any);
        }
        for (_, s) in &mut self.footprints {
            add(s);
        }
        for (_, s) in &mut self.paths {
            add(s);
        }
        add(&mut self.map_saver);
    }

    fn run(&mut self, mut poll: Poll, rx: Receiver<Command>) {
        self.register_all(&poll);
        let mut events = Events::with_capacity(64);
        loop {
            // Action client readers cannot be registered with mio, so keep a
            // short tick while a goal is pending and a slow one otherwise.
            let tick = if self.active_goal.is_some() || self.moving || self.pending_save.is_some() {
                Duration::from_millis(20)
            } else {
                Duration::from_millis(100)
            };
            if let Err(e) = poll.poll(&mut events, Some(tick))
                && e.kind() != std::io::ErrorKind::Interrupted
            {
                self.notify.log(
                    LogLevel::Error,
                    txt!("mio poll 失敗：{e}", "mio poll failed: {e}"),
                );
                break;
            }
            while let Ok(cmd) = rx.try_recv() {
                if matches!(cmd, Command::Shutdown) {
                    self.stop_robot();
                    self.node.stop_spinner();
                    return;
                }
                self.handle(cmd);
            }
            self.drain_topics();
            self.poll_actions();
            self.poll_save_map();
            self.deadman();
        }
        self.node.stop_spinner();
    }

    // ── Commands ────────────────────────────────────────────────────────────

    fn handle(&mut self, cmd: Command) {
        match cmd {
            Command::InitialPose(p) => {
                let mut cov = [0.0; 36];
                cov[0] = 0.25;
                cov[7] = 0.25;
                cov[35] = 0.068;
                let msg = PoseWithCovarianceStamped {
                    header: Header::now("map"),
                    pose: PoseWithCovariance {
                        pose: Pose::planar(p.x, p.y, p.yaw),
                        covariance: cov,
                    },
                };
                match self.initialpose.publish(msg) {
                    Ok(()) => self.notify.log(
                        LogLevel::Success,
                        txt!(
                            "📍 已送出 /initialpose (map)：({:.2}, {:.2}, {:.1}°)",
                            "📍 Sent /initialpose (map): ({:.2}, {:.2}, {:.1}°)",
                            p.x,
                            p.y,
                            p.yaw.to_degrees()
                        ),
                    ),
                    Err(e) => self.notify.log(
                        LogLevel::Error,
                        txt!(
                            "/initialpose 發送失敗：{e:?}",
                            "/initialpose send failed: {e:?}"
                        ),
                    ),
                }
            }
            Command::Goal(kind, poses) => self.send_goal(kind, &poses),
            Command::CancelAll => {
                let r1 = self.nav_client.cancel_all_goals().is_ok();
                let r2 = self.follow_client.cancel_all_goals().is_ok();
                let r3 = self.through_client.cancel_all_goals().is_ok();
                if r1 && r2 && r3 {
                    self.notify.log(
                        LogLevel::Warn,
                        txt!(
                            "🛑 已向三個 Nav2 action server 送出 Cancel All",
                            "🛑 Sent Cancel All to the three Nav2 action servers"
                        ),
                    );
                } else {
                    self.notify.log(
                        LogLevel::Error,
                        txt!(
                            "Cancel 請求部分發送失敗",
                            "Some cancel requests failed to send"
                        ),
                    );
                }
            }
            Command::CmdVel { linear, angular } => {
                self.publish_twist(linear, angular);
                self.last_cmd_vel = Some(Instant::now());
                self.moving = linear != 0.0 || angular != 0.0;
            }
            Command::SaveMap(path) => self.save_map(path),
            Command::Shutdown => {}
        }
    }

    fn publish_twist(&self, linear: f64, angular: f64) {
        let twist = Twist {
            linear: Vector3 {
                x: linear,
                y: 0.0,
                z: 0.0,
            },
            angular: Vector3 {
                x: 0.0,
                y: 0.0,
                z: angular,
            },
        };
        let res = match &self.cmd_vel {
            CmdVelPub::Plain(p) => p.publish(twist).map_err(|e| format!("{e:?}")),
            CmdVelPub::Stamped(p) => p
                .publish(TwistStamped {
                    header: Header::now("base_link"),
                    twist,
                })
                .map_err(|e| format!("{e:?}")),
        };
        if let Err(e) = res {
            log::warn!("cmd_vel publish failed: {e}");
        }
    }

    fn stop_robot(&mut self) {
        if self.moving {
            for _ in 0..3 {
                self.publish_twist(0.0, 0.0);
            }
            self.moving = false;
        }
    }

    fn deadman(&mut self) {
        if self.moving && self.last_cmd_vel.is_none_or(|t| t.elapsed() > DEADMAN) {
            self.stop_robot();
            self.notify.log(
                LogLevel::Warn,
                txt!(
                    "⚠️ 遙控指令中斷，已自動煞車（deadman）",
                    "⚠️ Teleop commands stopped; robot braked automatically (deadman)"
                ),
            );
        }
    }

    fn send_goal(&mut self, kind: ActionKind, poses: &[Pose2]) {
        let stamped: Vec<PoseStamped> = poses
            .iter()
            .map(|p| PoseStamped {
                header: Header::now("map"),
                pose: Pose::planar(p.x, p.y, p.yaw),
            })
            .collect();
        if stamped.is_empty() {
            return;
        }
        let sent = match kind {
            ActionKind::NavigateToPose => self
                .nav_client
                .send_goal(NavigateToPoseGoal {
                    pose: stamped[0].clone(),
                    behavior_tree: String::new(),
                })
                .map_err(|e| format!("{e:?}")),
            ActionKind::FollowWaypoints => self
                .follow_client
                .send_goal(FollowWaypointsGoal {
                    layout: self.nav2,
                    poses: stamped,
                })
                .map_err(|e| format!("{e:?}")),
            ActionKind::NavigateThroughPoses => self
                .through_client
                .send_goal(NavigateThroughPosesGoal {
                    poses: stamped,
                    behavior_tree: String::new(),
                })
                .map_err(|e| format!("{e:?}")),
        };
        match sent {
            Ok((req_id, goal_id)) => {
                self.active_goal = Some(ActiveGoal {
                    kind,
                    goal_id,
                    req_id,
                    accepted: false,
                    sent_at: Instant::now(),
                    last_status: None,
                });
                self.notify.log(
                    LogLevel::Info,
                    txt!(
                        "{} 已送出（{} 個點），等待 Nav2 回應…",
                        "{} sent ({} poses), waiting for Nav2…",
                        kind.label(),
                        poses.len()
                    ),
                );
            }
            Err(e) => {
                self.notify.send(Event::GoalRejected(
                    kind,
                    txt!("發送失敗：{e}", "send failed: {e}"),
                ));
            }
        }
    }

    // ── Actions ─────────────────────────────────────────────────────────────

    fn poll_actions(&mut self) {
        // Always drain the status readers so they do not back up.
        let mut statuses = Vec::new();
        for (kind, res) in [
            (
                ActionKind::NavigateToPose,
                drain_status(|| self.nav_client.receive_status()),
            ),
            (
                ActionKind::FollowWaypoints,
                drain_status(|| self.follow_client.receive_status()),
            ),
            (
                ActionKind::NavigateThroughPoses,
                drain_status(|| self.through_client.receive_status()),
            ),
        ] {
            statuses.push((kind, res));
        }

        let Some(goal) = self.active_goal.as_mut() else {
            return;
        };

        if !goal.accepted {
            let resp = match goal.kind {
                ActionKind::NavigateToPose => self.nav_client.receive_goal_response(goal.req_id),
                ActionKind::FollowWaypoints => {
                    self.follow_client.receive_goal_response(goal.req_id)
                }
                ActionKind::NavigateThroughPoses => {
                    self.through_client.receive_goal_response(goal.req_id)
                }
            };
            match resp {
                Ok(Some(r)) if r.accepted => {
                    goal.accepted = true;
                    self.notify.send(Event::GoalAccepted(goal.kind));
                }
                Ok(Some(_)) => {
                    let kind = goal.kind;
                    self.active_goal = None;
                    self.notify.send(Event::GoalRejected(
                        kind,
                        txt!("Nav2 拒絕了這個目標", "Nav2 rejected the goal"),
                    ));
                    return;
                }
                Ok(None) if goal.sent_at.elapsed() > GOAL_RESPONSE_TIMEOUT => {
                    let kind = goal.kind;
                    self.active_goal = None;
                    self.notify.send(Event::GoalRejected(
                        kind,
                        txt!(
                            "5 秒內沒有回應：請確認 Nav2 已啟動，以及連線設定中的「機器人 RMW」是否正確",
                            "No response in 5 s: check that Nav2 is running and that \"Robot RMW\" in the connection settings is correct"
                        ),
                    ));
                    return;
                }
                Ok(None) => {}
                Err(e) => log::debug!("goal response read error: {e:?}"),
            }
        }

        // Status of *our* goal on *its* action server only.
        let Some(goal) = self.active_goal.as_mut() else {
            return;
        };
        for (kind, arrays) in statuses {
            if kind != goal.kind {
                continue;
            }
            for arr in arrays {
                if let Some(gs) = arr
                    .status_list
                    .iter()
                    .find(|s| s.goal_info.goal_id == goal.goal_id)
                    && goal.last_status != Some(gs.status)
                {
                    goal.last_status = Some(gs.status);
                    if !goal.accepted && gs.status != GoalStatusEnum::Unknown {
                        goal.accepted = true; // status can arrive before the response
                    }
                    self.notify.send(Event::GoalStatus(kind, gs.status));
                }
            }
        }
        if matches!(
            goal.last_status,
            Some(GoalStatusEnum::Succeeded | GoalStatusEnum::Canceled | GoalStatusEnum::Aborted)
        ) {
            self.active_goal = None;
        }
    }

    // ── Topics ──────────────────────────────────────────────────────────────

    // ── Map saving ──────────────────────────────────────────────────────────

    fn save_map(&mut self, path: String) {
        if self.pending_save.is_some() {
            self.notify.log(
                LogLevel::Warn,
                txt!(
                    "上一個儲存地圖的請求還在等待回應",
                    "Still waiting for the previous save-map request"
                ),
            );
            return;
        }
        let req = SaveMapRequest {
            map_topic: "map".into(),
            map_url: path.clone(),
            image_format: "pgm".into(),
            map_mode: "trinary".into(),
            free_thresh: 0.25,
            occupied_thresh: 0.65,
        };
        match self.map_saver.send_request(req) {
            Ok(req_id) => {
                self.notify.log(
                    LogLevel::Info,
                    txt!(
                        "💾 已請機器人儲存地圖：{path}.yaml / .pgm，等待回應…",
                        "💾 Asked the robot to save the map: {path}.yaml / .pgm, waiting…"
                    ),
                );
                self.pending_save = Some((req_id, path, Instant::now()));
            }
            Err(e) => self.notify.send(Event::MapSaved(Err(txt!(
                "發送失敗：{e:?}",
                "send failed: {e:?}"
            )))),
        }
    }

    fn poll_save_map(&mut self) {
        loop {
            match self.map_saver.receive_response() {
                Ok(Some((req_id, resp))) => {
                    let Some((pending_id, path, _)) = &self.pending_save else {
                        continue;
                    };
                    if req_id != *pending_id {
                        continue; // a stale reply, or one for another client
                    }
                    let result = if resp.result {
                        Ok(path.clone())
                    } else {
                        Err(txt!(
                            "機器人的 map_saver 回報失敗：請確認資料夾存在、有寫入權限，且 /map 有資料",
                            "The robot's map_saver reported failure: check that the folder exists and is writable, and that /map has data"
                        ))
                    };
                    self.pending_save = None;
                    self.notify.send(Event::MapSaved(result));
                }
                Ok(None) => break,
                Err(e) => {
                    log::warn!("map_saver response: {e:?}");
                    break;
                }
            }
        }
        if let Some((_, _, sent)) = &self.pending_save
            && sent.elapsed() > SAVE_MAP_TIMEOUT
        {
            self.pending_save = None;
            let secs = SAVE_MAP_TIMEOUT.as_secs();
            self.notify.send(Event::MapSaved(Err(txt!(
                "{secs} 秒內沒有回應：請確認機器人上有執行 map_saver_server（Nav2 的 SLAM 模式會自動啟動），以及「機器人 RMW」設定正確",
                "No response in {secs} s: check that map_saver_server runs on the robot (Nav2's SLAM mode starts it) and that \"Robot RMW\" is correct"
            ))));
        }
    }

    fn first_seen(&mut self, topic: &'static str) {
        if self.seen.insert(topic) {
            self.notify.log(
                LogLevel::Info,
                txt!("📡 收到 {topic}", "📡 Receiving {topic}"),
            );
        }
    }

    fn drain_topics(&mut self) {
        let notify = self.notify.clone();

        // TF
        let mut tf_msgs = Vec::new();
        drain(&self.tf_sub, "/tf", &mut self.bad, &notify, |m| {
            tf_msgs.push(m)
        });
        drain(&self.tf_static, "/tf_static", &mut self.bad, &notify, |m| {
            tf_msgs.push(m)
        });
        if !tf_msgs.is_empty() {
            let mut tf = self.tf.write().unwrap();
            for m in &tf_msgs {
                for t in &m.transforms {
                    tf.update(
                        &t.header.frame_id,
                        &t.child_frame_id,
                        Iso3::from_msg(&t.transform),
                    );
                }
            }
            drop(tf);
            self.first_seen("/tf");
            notify.ctx.request_repaint();
        }

        // Scan: keep only the newest.
        let mut last_scan = None;
        drain(&self.scan, "/scan", &mut self.bad, &notify, |m| {
            last_scan = Some(m)
        });
        if let Some(s) = last_scan {
            self.first_seen("/scan");
            let mut pts = Vec::with_capacity(s.ranges.len());
            for (i, &r) in s.ranges.iter().enumerate() {
                if r.is_finite() && r >= s.range_min && r <= s.range_max {
                    let a = s.angle_min + i as f32 * s.angle_increment;
                    pts.push([r * a.cos(), r * a.sin()]);
                }
            }
            notify.send(Event::Scan {
                frame: s.header.frame_id,
                points: pts,
            });
        }

        // Occupancy grids
        let mut new_grids = Vec::new();
        for g in &mut self.grids {
            let mut latest = None;
            drain(&g.latched, g.topic, &mut self.bad, &notify, |m| {
                latest = Some(m)
            });
            drain(&g.any, g.topic, &mut self.bad, &notify, |m| {
                latest = Some(m)
            });
            if let Some(m) = latest {
                let key = (m.header.stamp, m.info.width, m.info.height);
                if g.last_stamp == Some(key) {
                    continue; // same map through the second reader
                }
                g.last_stamp = Some(key);
                new_grids.push((g.topic, g.layer, m));
            }
        }
        for (topic, layer, m) in new_grids {
            self.first_seen(topic);
            self.on_grid(layer, m);
        }

        let mut updates = Vec::new();
        drain(
            &self.map_updates,
            "/map_updates",
            &mut self.bad,
            &notify,
            |m| updates.push(m),
        );
        for u in updates {
            self.on_map_update(u);
        }

        // Footprint: prefer the local costmap one.
        let mut fp = Vec::new();
        for (topic, sub) in &self.footprints {
            drain(sub, topic, &mut self.bad, &notify, |m| fp.push((*topic, m)));
        }
        for (topic, m) in fp {
            let is_local = topic.starts_with("/local");
            if is_local {
                self.local_fp_seen = Some(Instant::now());
            } else if self
                .local_fp_seen
                .is_some_and(|t| t.elapsed() < Duration::from_secs(2))
            {
                continue;
            }
            self.first_seen(topic);
            let points = m.polygon.points.iter().map(|p| [p.x, p.y]).collect();
            notify.send(Event::Footprint {
                frame: m.header.frame_id,
                points,
            });
        }

        // Paths
        let mut paths = Vec::new();
        for (topic, sub) in &self.paths {
            let mut last = None;
            drain(sub, topic, &mut self.bad, &notify, |m| last = Some(m));
            if let Some(m) = last {
                paths.push((*topic, m));
            }
        }
        for (topic, m) in paths {
            self.first_seen(topic);
            let points = m
                .poses
                .iter()
                .map(|p| [p.pose.position.x as f32, p.pose.position.y as f32])
                .collect();
            notify.send(Event::Path {
                topic,
                frame: m.header.frame_id,
                points,
            });
        }

        let mut amcl = None;
        drain(&self.amcl, "/amcl_pose", &mut self.bad, &notify, |m| {
            amcl = Some(m)
        });
        if let Some(m) = amcl {
            self.first_seen("/amcl_pose");
            let p = m.pose.pose;
            notify.send(Event::AmclPose(Pose2 {
                x: p.position.x,
                y: p.position.y,
                yaw: p.orientation.yaw(),
            }));
        }
    }

    fn on_grid(&mut self, layer: MapLayer, m: OccupancyGrid) {
        let (w, h) = (m.info.width, m.info.height);
        if w == 0 || h == 0 || m.data.len() != (w as usize) * (h as usize) {
            self.notify.log(
                LogLevel::Warn,
                txt!(
                    "地圖大小不符：{w}x{h} 但有 {} 個格子",
                    "Map size mismatch: {w}x{h} but {} cells",
                    m.data.len()
                ),
            );
            return;
        }
        let o = m.info.origin;
        let origin = Iso3::new(
            [o.position.x, o.position.y, o.position.z],
            [
                o.orientation.x,
                o.orientation.y,
                o.orientation.z,
                o.orientation.w,
            ],
        );
        let rgba = grid_to_rgba(layer, &m.data);
        if layer == MapLayer::Static {
            self.static_map = Some((w, h, m.data));
        }
        self.notify.send(Event::Map(Arc::new(GridMap {
            layer,
            frame_id: m.header.frame_id,
            resolution: m.info.resolution,
            width: w,
            height: h,
            origin,
            rgba,
        })));
    }

    fn on_map_update(&mut self, u: OccupancyGridUpdate) {
        let Some((gw, gh, data)) = self.static_map.as_mut() else {
            return;
        };
        let (ux, uy, uw, uh) = (u.x, u.y, u.width, u.height);
        if ux < 0 || uy < 0 || u.data.len() != (uw as usize) * (uh as usize) {
            return;
        }
        let (ux, uy) = (ux as u32, uy as u32);
        if ux + uw > *gw || uy + uh > *gh {
            return;
        }
        for row in 0..uh {
            let dst = ((uy + row) * *gw + ux) as usize;
            let src = (row * uw) as usize;
            data[dst..dst + uw as usize].copy_from_slice(&u.data[src..src + uw as usize]);
        }
        self.first_seen("/map_updates");
        self.notify.send(Event::StaticMapPatch(MapPatch {
            x: ux,
            y: uy,
            width: uw,
            height: uh,
            rgba: grid_to_rgba(MapLayer::Static, &u.data),
        }));
    }
}

fn drain_status(
    mut f: impl FnMut() -> ros2_client::ReadResult<Option<ros2_client::action_msgs::GoalStatusArray>>,
) -> Vec<ros2_client::action_msgs::GoalStatusArray> {
    let mut v = Vec::new();
    // Bounded, in case a reader keeps returning data.
    for _ in 0..32 {
        match f() {
            Ok(Some(a)) => v.push(a),
            _ => break,
        }
    }
    v
}

#[cfg(test)]
mod tests {
    use super::name;

    #[test]
    fn splits_ros_names() {
        assert!(name("/scan").is_ok());
        assert!(name("/local_costmap/published_footprint").is_ok());
        assert!(name("/navigate_to_pose").is_ok());
    }
}
