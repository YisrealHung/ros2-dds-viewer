//! Application state and UI.

use std::collections::VecDeque;
use std::net::IpAddr;
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender};
use egui::{Color32, RichText};
use ros2_client::action_msgs::GoalStatusEnum;

use crate::dds::{ActionKind, Command, ConnectConfig, DdsHandle, Event, LogLevel, Pose2, RobotRmw};
use crate::firewall;
use crate::msgs::Nav2Layout;
use crate::view::{Layers, MapView, Tool, Visibility};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppMode {
    Navigation,
    Mapping,
}

const TELEOP_PERIOD: Duration = Duration::from_millis(100);
const MAX_LOG: usize = 500;
/// Default folder for maps saved on the robot.
const DEFAULT_SAVE_DIR: &str = "/home/ros2bot/";

struct LogLine {
    time: String,
    level: LogLevel,
    text: String,
}

struct Badge {
    text: String,
    color: Color32,
}

struct ConnectForm {
    domain_id: u16,
    interfaces: Vec<(String, Option<IpAddr>)>,
    iface: usize,
    rmw: RobotRmw,
    nav2: Nav2Layout,
    twist_stamped: bool,
    mode: AppMode,
}

impl ConnectForm {
    fn new() -> Self {
        let mut interfaces = vec![("自動（所有可用網卡）".to_owned(), None)];
        for (ip, name) in crate::dds::usable_interfaces() {
            interfaces.push((format!("{ip} — {name}"), Some(ip)));
        }
        ConnectForm {
            domain_id: 0,
            interfaces,
            iface: 0,
            rmw: RobotRmw::FastDds,
            nav2: Nav2Layout::Humble,
            twist_stamped: false,
            mode: AppMode::Navigation,
        }
    }
}

struct Teleop {
    linear: f64,
    angular: f64,
    /// Command currently being sent (linear ratio, angular ratio).
    active: (f64, f64),
    last_sent: Option<Instant>,
}

pub struct ViewerApp {
    form: ConnectForm,
    dds: Option<DdsHandle>,
    events_tx: Sender<Event>,
    events_rx: Receiver<Event>,
    connected: bool,
    mode: AppMode,

    view: MapView,
    layers: Layers,
    vis: Visibility,
    tool: Tool,
    localized: bool,
    waypoints: Vec<Pose2>,
    navigating: Option<ActionKind>,
    badge: Badge,
    log: VecDeque<LogLine>,
    frames: Vec<String>,
    amcl: Option<Pose2>,

    teleop: Teleop,
    /// Where map_saver writes on the robot (edited in SLAM mode).
    save_path: String,
    saving: bool,
    firewall_ok: bool,
    firewall_rx: Option<Receiver<Result<(), String>>>,
}

impl ViewerApp {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        crate::fonts::install(&cc.egui_ctx);
        cc.egui_ctx.set_theme(egui::Theme::Dark);
        let (events_tx, events_rx) = crossbeam_channel::unbounded();
        let mut app = ViewerApp {
            form: ConnectForm::new(),
            dds: None,
            events_tx,
            events_rx,
            connected: false,
            mode: AppMode::Navigation,
            view: MapView::default(),
            layers: Layers::default(),
            vis: Visibility::default(),
            tool: Tool::None,
            localized: false,
            waypoints: Vec::new(),
            navigating: None,
            badge: Badge {
                text: "尚未連線".into(),
                color: Color32::GRAY,
            },
            log: VecDeque::new(),
            frames: vec!["map".into()],
            amcl: None,
            teleop: Teleop {
                linear: 0.20,
                angular: 0.50,
                active: (0.0, 0.0),
                last_sent: None,
            },
            save_path: DEFAULT_SAVE_DIR.into(),
            saving: false,
            firewall_ok: firewall::rule_exists(),
            firewall_rx: None,
        };
        app.log(
            LogLevel::Info,
            "請在左側設定網卡與 Domain，然後按「連線」。",
        );

        // Developer/demo shortcut: ROS2_VIEWER_AUTOCONNECT=<domain> [ROS2_VIEWER_MODE=mapping]
        if let Some(domain) = std::env::var("ROS2_VIEWER_AUTOCONNECT")
            .ok()
            .and_then(|d| d.parse().ok())
        {
            app.form.domain_id = domain;
            if std::env::var("ROS2_VIEWER_MODE").is_ok_and(|m| m == "mapping") {
                app.form.mode = AppMode::Mapping;
            }
            app.connect(&cc.egui_ctx);
        }
        app
    }

    fn log(&mut self, level: LogLevel, text: impl Into<String>) {
        let time = chrono_like_now();
        self.log.push_back(LogLine {
            time,
            level,
            text: text.into(),
        });
        while self.log.len() > MAX_LOG {
            self.log.pop_front();
        }
    }

    fn set_badge(&mut self, text: impl Into<String>, color: Color32) {
        self.badge = Badge {
            text: text.into(),
            color,
        };
    }

    fn send(&self, cmd: Command) {
        if let Some(d) = &self.dds {
            d.send(cmd);
        }
    }

    // ── Connection ──────────────────────────────────────────────────────────

    fn connect(&mut self, ctx: &egui::Context) {
        self.disconnect();
        let cfg = ConnectConfig {
            domain_id: self.form.domain_id,
            interface: self.form.interfaces[self.form.iface].1,
            rmw: self.form.rmw,
            nav2: self.form.nav2,
            twist_stamped: self.form.twist_stamped,
        };
        match DdsHandle::connect(cfg, self.events_tx.clone(), ctx.clone()) {
            Ok(h) => {
                self.dds = Some(h);
                self.mode = self.form.mode;
                self.layers = Layers::default();
                self.view.request_fit();
                self.localized = self.mode == AppMode::Mapping;
                self.waypoints.clear();
                self.navigating = None;
                self.tool = Tool::None;
                self.set_badge("⏳ 連線中…", Color32::from_rgb(0, 200, 255));
            }
            Err(e) => self.log(LogLevel::Error, format!("無法啟動 DDS：{e:#}")),
        }
    }

    fn disconnect(&mut self) {
        if self.dds.is_some() {
            self.stop_teleop();
            self.dds = None; // Drop joins the worker (it stops the robot first)
            self.connected = false;
            self.saving = false;
        }
    }

    // ── Events from the DDS worker ──────────────────────────────────────────

    fn process_events(&mut self, ctx: &egui::Context) {
        while let Ok(ev) = self.events_rx.try_recv() {
            match ev {
                Event::Connected => {
                    self.connected = true;
                    if self.mode == AppMode::Mapping {
                        self.set_badge(
                            "🗺️ SLAM 建圖模式：即時更新中",
                            Color32::from_rgb(155, 206, 193),
                        );
                    } else {
                        self.set_badge(
                            "🔒 請用「2D Pose Estimate」設定機器人初始位置",
                            Color32::from_rgb(255, 182, 166),
                        );
                    }
                }
                Event::Disconnected(msg) => {
                    self.connected = false;
                    self.dds = None;
                    self.set_badge("❌ 已中斷連線", Color32::from_rgb(255, 120, 120));
                    self.log(LogLevel::Error, msg);
                }
                Event::Log(level, text) => self.log(level, text),
                Event::Map(g) => {
                    let first_static = g.layer == crate::colors::MapLayer::Static
                        && self.layers.static_map.is_none();
                    self.layers.set_map(ctx, &g);
                    if first_static {
                        self.view.request_fit();
                        self.log(
                            LogLevel::Success,
                            format!(
                                "🗺️ 載入地圖 {}×{}，解析度 {:.3} m/格",
                                g.width, g.height, g.resolution
                            ),
                        );
                    }
                }
                Event::StaticMapPatch(p) => {
                    self.layers.patch_static(&p);
                }
                Event::Scan { frame, points } => self.layers.scan = Some((frame, points)),
                Event::Footprint { frame, points } => self.layers.footprint = Some((frame, points)),
                Event::Path {
                    topic,
                    frame,
                    points,
                } => {
                    self.layers.paths.insert(topic, (frame, points));
                }
                Event::AmclPose(p) => self.amcl = Some(p),
                Event::GoalAccepted(kind) => {
                    self.set_badge(
                        format!("📍 {} 已被 Nav2 接受", kind.label()),
                        Color32::from_rgb(155, 206, 193),
                    );
                    self.log(
                        LogLevel::Info,
                        format!("{} 已被 Nav2 接受 (ACCEPTED)", kind.label()),
                    );
                }
                Event::GoalRejected(kind, why) => {
                    self.navigating = None;
                    self.set_badge(
                        format!("⚠️ {} 未被接受", kind.label()),
                        Color32::from_rgb(255, 182, 166),
                    );
                    self.log(LogLevel::Error, format!("{}：{why}", kind.label()));
                }
                Event::GoalStatus(kind, status) => self.on_goal_status(kind, status),
                Event::MapSaved(result) => {
                    self.saving = false;
                    match result {
                        Ok(path) => {
                            self.set_badge(
                                "💾 地圖已儲存到機器人",
                                Color32::from_rgb(120, 230, 160),
                            );
                            self.log(
                                LogLevel::Success,
                                format!("💾 地圖已儲存到機器人：{path}.yaml、{path}.pgm"),
                            );
                        }
                        Err(why) => {
                            self.set_badge("⚠️ 儲存地圖失敗", Color32::from_rgb(255, 120, 120));
                            self.log(LogLevel::Error, format!("儲存地圖失敗：{why}"));
                        }
                    }
                }
            }
        }
    }

    fn on_goal_status(&mut self, kind: ActionKind, status: GoalStatusEnum) {
        let label = kind.label();
        let (text, color, level) = match status {
            GoalStatusEnum::Accepted => (
                "📍 目標已接收 (ACCEPTED)".to_owned(),
                Color32::from_rgb(155, 206, 193),
                LogLevel::Info,
            ),
            GoalStatusEnum::Executing => (
                "🔄 導航執行中 (EXECUTING)".to_owned(),
                Color32::from_rgb(103, 162, 197),
                LogLevel::Info,
            ),
            GoalStatusEnum::Canceling => (
                "⏳ 取消中 (CANCELING)".to_owned(),
                Color32::from_rgb(255, 200, 120),
                LogLevel::Warn,
            ),
            GoalStatusEnum::Succeeded => {
                let what = if kind == ActionKind::NavigateToPose {
                    "已抵達目標"
                } else {
                    "所有巡航點都已完成"
                };
                (
                    format!("🎉 {what} (SUCCEEDED)"),
                    Color32::from_rgb(120, 230, 160),
                    LogLevel::Success,
                )
            }
            GoalStatusEnum::Canceled => (
                "🛑 導航已取消 (CANCELED)".to_owned(),
                Color32::from_rgb(255, 200, 120),
                LogLevel::Warn,
            ),
            GoalStatusEnum::Aborted => (
                "⚠️ 導航失敗：找不到路徑或被障礙物卡住 (ABORTED)".to_owned(),
                Color32::from_rgb(255, 120, 120),
                LogLevel::Error,
            ),
            GoalStatusEnum::Unknown => return,
        };
        self.set_badge(format!("{label} {text}"), color);
        self.log(level, format!("{label} {text}"));
        if matches!(
            status,
            GoalStatusEnum::Succeeded | GoalStatusEnum::Canceled | GoalStatusEnum::Aborted
        ) {
            self.navigating = None;
        }
    }

    // ── Pose picking ────────────────────────────────────────────────────────

    /// Convert a pose picked in the fixed frame into the map frame
    /// (initial pose and goals are always sent in `map`).
    fn to_map_frame(&self, p: Pose2) -> Option<Pose2> {
        if self.view.fixed_frame == "map" {
            return Some(p);
        }
        let tf = self.dds.as_ref()?.tf.read().ok()?;
        let t = tf.lookup("map", &self.view.fixed_frame)?;
        let q = t.apply([p.x, p.y, 0.0]);
        Some(Pose2 {
            x: q[0],
            y: q[1],
            yaw: p.yaw + t.yaw(),
        })
    }

    /// Waypoints are stored in the map frame; convert for display.
    fn waypoints_in_fixed(&self) -> Vec<Pose2> {
        if self.view.fixed_frame == "map" {
            return self.waypoints.clone();
        }
        let Some(t) = self
            .dds
            .as_ref()
            .and_then(|d| d.tf.read().ok()?.lookup(&self.view.fixed_frame, "map"))
        else {
            return Vec::new();
        };
        self.waypoints
            .iter()
            .map(|w| {
                let q = t.apply([w.x, w.y, 0.0]);
                Pose2 {
                    x: q[0],
                    y: q[1],
                    yaw: w.yaw + t.yaw(),
                }
            })
            .collect()
    }

    fn on_picked(&mut self, tool: Tool, pose: Pose2) {
        let Some(p) = self.to_map_frame(pose) else {
            self.log(
                LogLevel::Error,
                format!("找不到 {} → map 的 TF，無法換算座標", self.view.fixed_frame),
            );
            return;
        };
        match tool {
            Tool::InitialPose => {
                self.send(Command::InitialPose(p));
                if !self.localized {
                    self.localized = true;
                    self.set_badge(
                        "📍 已完成初始定位，功能已解鎖",
                        Color32::from_rgb(155, 206, 193),
                    );
                }
                self.tool = Tool::None;
            }
            Tool::Goal => {
                self.send(Command::Goal(ActionKind::NavigateToPose, vec![p]));
                self.navigating = Some(ActionKind::NavigateToPose);
                self.tool = Tool::None;
            }
            Tool::AddWaypoint => {
                self.waypoints.push(p);
                self.log(
                    LogLevel::Info,
                    format!(
                        "➕ 巡航點 W{}：({:.2}, {:.2})",
                        self.waypoints.len(),
                        p.x,
                        p.y
                    ),
                );
            }
            Tool::None => {}
        }
    }

    // ── Teleop ──────────────────────────────────────────────────────────────

    fn stop_teleop(&mut self) {
        if self.teleop.active != (0.0, 0.0) {
            self.send(Command::CmdVel {
                linear: 0.0,
                angular: 0.0,
            });
        }
        self.teleop.active = (0.0, 0.0);
        self.teleop.last_sent = None;
    }

    /// Called every frame with the ratios requested by keys/buttons.
    fn drive(&mut self, ctx: &egui::Context, want: (f64, f64)) {
        if want == (0.0, 0.0) {
            self.stop_teleop();
            return;
        }
        let due = want != self.teleop.active
            || self
                .teleop
                .last_sent
                .is_none_or(|t| t.elapsed() >= TELEOP_PERIOD);
        if due {
            self.send(Command::CmdVel {
                linear: want.0 * self.teleop.linear,
                angular: want.1 * self.teleop.angular,
            });
            self.teleop.active = want;
            self.teleop.last_sent = Some(Instant::now());
        }
        ctx.request_repaint_after(Duration::from_millis(50));
    }

    // ── UI ──────────────────────────────────────────────────────────────────

    fn connection_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("連線設定");
        let busy = self.dds.is_some();
        ui.add_enabled_ui(!busy, |ui| {
            egui::Grid::new("conn")
                .num_columns(2)
                .spacing([8.0, 6.0])
                .show(ui, |ui| {
                    ui.label("本機網卡");
                    egui::ComboBox::from_id_salt("iface")
                        .width(190.0)
                        .selected_text(self.form.interfaces[self.form.iface].0.clone())
                        .show_ui(ui, |ui| {
                            for (i, (label, _)) in self.form.interfaces.iter().enumerate() {
                                ui.selectable_value(&mut self.form.iface, i, label);
                            }
                        });
                    ui.end_row();

                    ui.label("ROS_DOMAIN_ID");
                    ui.add(egui::DragValue::new(&mut self.form.domain_id).range(0..=232));
                    ui.end_row();

                    ui.label("機器人 RMW");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.form.rmw, RobotRmw::FastDds, "Fast DDS");
                        ui.selectable_value(
                            &mut self.form.rmw,
                            RobotRmw::CycloneDds,
                            "Cyclone DDS",
                        );
                    });
                    ui.end_row();

                    ui.label("Nav2 版本");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.form.nav2, Nav2Layout::Humble, "Humble");
                        ui.selectable_value(&mut self.form.nav2, Nav2Layout::Jazzy, "Iron / Jazzy");
                    });
                    ui.end_row();

                    ui.label("/cmd_vel 型別");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.form.twist_stamped, false, "Twist");
                        ui.selectable_value(&mut self.form.twist_stamped, true, "TwistStamped");
                    });
                    ui.end_row();

                    ui.label("模式");
                    ui.horizontal(|ui| {
                        ui.selectable_value(
                            &mut self.form.mode,
                            AppMode::Navigation,
                            "🚀 Nav2 導航",
                        );
                        ui.selectable_value(&mut self.form.mode, AppMode::Mapping, "🗺️ SLAM 建圖");
                    });
                    ui.end_row();
                });
        });
        ui.horizontal(|ui| {
            if busy {
                if ui.button("⏹ 中斷連線").clicked() {
                    self.disconnect();
                    self.set_badge("尚未連線", Color32::GRAY);
                    self.log(LogLevel::Warn, "已中斷連線");
                }
            } else if ui.button(RichText::new("▶ 連線").strong()).clicked() {
                let ctx = ui.ctx().clone();
                self.connect(&ctx);
            }
            let (dot, txt) = if self.connected {
                (Color32::from_rgb(80, 220, 120), "已連線")
            } else {
                (Color32::GRAY, "未連線")
            };
            ui.colored_label(dot, format!("● {txt}"));
        });

        if !self.firewall_ok {
            ui.add_space(4.0);
            ui.colored_label(
                Color32::from_rgb(255, 200, 120),
                "⚠ 尚未設定防火牆規則，可能收不到機器人資料",
            );
            let waiting = self.firewall_rx.is_some();
            if ui
                .add_enabled(
                    !waiting,
                    egui::Button::new("🛡 允許此程式通過防火牆（需要管理員）"),
                )
                .clicked()
            {
                let (tx, rx) = crossbeam_channel::bounded(1);
                let ctx = ui.ctx().clone();
                std::thread::spawn(move || {
                    let _ = tx.send(firewall::add_rule());
                    ctx.request_repaint();
                });
                self.firewall_rx = Some(rx);
            }
        }
    }

    fn status_ui(&mut self, ui: &mut egui::Ui) {
        egui::Frame::new()
            .fill(self.badge.color.gamma_multiply(0.18))
            .stroke(egui::Stroke::new(1.0, self.badge.color))
            .corner_radius(5.0)
            .inner_margin(8.0)
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(
                    RichText::new(&self.badge.text)
                        .color(self.badge.color)
                        .strong(),
                );
            });
    }

    fn layers_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("圖層與視角");
        let unlocked = self.localized;
        ui.checkbox(&mut self.vis.static_map, "🗺️ 靜態地圖 /map");
        ui.add_enabled_ui(unlocked, |ui| {
            ui.checkbox(&mut self.vis.global_costmap, "🌐 Global Costmap");
            ui.checkbox(&mut self.vis.local_costmap, "⚡ Local Costmap");
            ui.checkbox(&mut self.vis.footprint, "📐 Footprint");
            ui.checkbox(&mut self.vis.path, "🟢 Nav2 路徑");
            ui.checkbox(&mut self.vis.scan, "🟡 LiDAR /scan");
        });
        ui.checkbox(&mut self.vis.grid, "格線 (1 m)");
        ui.horizontal(|ui| {
            ui.label("Fixed Frame");
            egui::ComboBox::from_id_salt("fixed")
                .selected_text(self.view.fixed_frame.clone())
                .show_ui(ui, |ui| {
                    for f in &self.frames {
                        ui.selectable_value(&mut self.view.fixed_frame, f.clone(), f);
                    }
                });
        });
        if ui.button("🎥 重置為地圖全覽 (F)").clicked() {
            self.view.request_fit();
        }
    }

    fn nav_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("Nav2 導航");
        let busy = self.navigating.is_some();
        let tool_btn =
            |ui: &mut egui::Ui, cur: &mut Tool, tool: Tool, label: &str, enabled: bool| {
                let r = ui.add_enabled(enabled, egui::Button::selectable(*cur == tool, label));
                if r.clicked() {
                    *cur = if *cur == tool { Tool::None } else { tool };
                }
            };
        let can = self.connected;
        tool_btn(
            ui,
            &mut self.tool,
            Tool::InitialPose,
            "📍 2D Pose Estimate (/initialpose)",
            can && !busy,
        );
        tool_btn(
            ui,
            &mut self.tool,
            Tool::Goal,
            "🎯 Nav2 Goal (/navigate_to_pose)",
            can && self.localized && !busy,
        );
        if ui
            .add_enabled(
                can && self.localized,
                egui::Button::new(
                    RichText::new("🛑 取消導航 (Cancel All)")
                        .color(Color32::from_rgb(255, 160, 150)),
                ),
            )
            .clicked()
        {
            self.send(Command::CancelAll);
        }

        ui.separator();
        ui.label(format!(
            "巡航點（{} 個，座標為 map frame）",
            self.waypoints.len()
        ));
        egui::ScrollArea::vertical()
            .id_salt("wps")
            .max_height(110.0)
            .show(ui, |ui| {
                for (i, w) in self.waypoints.iter().enumerate() {
                    ui.monospace(format!(
                        "W{}: ({:7.2}, {:7.2})  {:4.0}°",
                        i + 1,
                        w.x,
                        w.y,
                        w.yaw.to_degrees()
                    ));
                }
            });
        ui.horizontal(|ui| {
            tool_btn(
                ui,
                &mut self.tool,
                Tool::AddWaypoint,
                "➕ 新增巡航點",
                can && self.localized && !busy,
            );
            if ui
                .add_enabled(
                    !self.waypoints.is_empty() && !busy,
                    egui::Button::new("🧹 清空"),
                )
                .clicked()
            {
                self.waypoints.clear();
            }
        });
        let ready = can && self.localized && !busy && !self.waypoints.is_empty();
        ui.horizontal(|ui| {
            for (kind, label) in [
                (ActionKind::FollowWaypoints, "🚩 Waypoint Following"),
                (ActionKind::NavigateThroughPoses, "🚀 Nav Through Poses"),
            ] {
                let text = if self.navigating == Some(kind) {
                    "⏳ 執行中…".to_owned()
                } else {
                    label.to_owned()
                };
                if ui.add_enabled(ready, egui::Button::new(text)).clicked() {
                    self.tool = Tool::None;
                    self.send(Command::Goal(kind, self.waypoints.clone()));
                    self.navigating = Some(kind);
                }
            }
        });
        if !self.localized && self.connected {
            ui.colored_label(
                Color32::from_rgb(255, 182, 166),
                "🔒 請先完成 2D Pose Estimate 才能導航",
            );
        }
    }

    fn teleop_ui(&mut self, ui: &mut egui::Ui) -> (f64, f64) {
        ui.heading("🎮 遙控 /cmd_vel");
        ui.horizontal(|ui| {
            ui.label("線速");
            ui.add(
                egui::Slider::new(&mut self.teleop.linear, 0.01..=0.26)
                    .suffix(" m/s")
                    .fixed_decimals(2),
            );
        });
        ui.horizontal(|ui| {
            ui.label("角速");
            ui.add(
                egui::Slider::new(&mut self.teleop.angular, 0.1..=2.84)
                    .suffix(" rad/s")
                    .fixed_decimals(2),
            );
        });

        let mut want = (0.0, 0.0);
        let hold = |ui: &mut egui::Ui, label: &str| {
            ui.add_sized([86.0, 34.0], egui::Button::new(label))
                .is_pointer_button_down_on()
        };
        egui::Grid::new("teleop")
            .spacing([4.0, 4.0])
            .show(ui, |ui| {
                ui.label("");
                if hold(ui, "⬆ 前進") {
                    want.0 += 1.0;
                }
                ui.label("");
                ui.end_row();
                if hold(ui, "⟲ 左轉") {
                    want.1 += 1.0;
                }
                if ui
                    .add_sized(
                        [86.0, 34.0],
                        egui::Button::new(
                            RichText::new("🛑 煞車").color(Color32::from_rgb(255, 150, 150)),
                        ),
                    )
                    .clicked()
                {
                    want = (0.0, 0.0);
                }
                if hold(ui, "⟳ 右轉") {
                    want.1 -= 1.0;
                }
                ui.end_row();
                ui.label("");
                if hold(ui, "⬇ 後退") {
                    want.0 -= 1.0;
                }
                ui.end_row();
            });
        ui.small(
            "方向鍵 ↑↓←→ 移動（可同時前進+轉彎），放開即停；空白鍵煞車。視窗失去焦點會自動煞車。",
        );
        self.save_map_ui(ui);
        want
    }

    fn save_map_ui(&mut self, ui: &mut egui::Ui) {
        ui.separator();
        ui.heading("💾 儲存地圖");
        ui.label("儲存位置（機器人上的路徑）");
        ui.add(
            egui::TextEdit::singleline(&mut self.save_path)
                .hint_text(DEFAULT_SAVE_DIR)
                .desired_width(f32::INFINITY),
        );
        ui.small("以 / 結尾時自動命名為 map_日期_時間；會產生 .yaml 與 .pgm 兩個檔案。");
        let label = if self.saving {
            "⏳ 儲存中…"
        } else {
            "💾 儲存地圖"
        };
        if ui
            .add_enabled(self.connected && !self.saving, egui::Button::new(label))
            .clicked()
        {
            match resolve_map_path(&self.save_path, &timestamp_for_file()) {
                Ok(path) => {
                    self.send(Command::SaveMap(path));
                    self.saving = true;
                }
                Err(why) => self.log(LogLevel::Error, format!("儲存地圖：{why}")),
            }
        }
    }

    fn log_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("系統日誌");
            if ui.small_button("🧹 清除").clicked() {
                self.log.clear();
            }
        });
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for l in &self.log {
                    let color = match l.level {
                        LogLevel::Info => Color32::from_rgb(150, 200, 230),
                        LogLevel::Success => Color32::from_rgb(130, 230, 160),
                        LogLevel::Warn => Color32::from_rgb(255, 200, 120),
                        LogLevel::Error => Color32::from_rgb(255, 130, 130),
                    };
                    ui.label(
                        RichText::new(format!("[{}] {}", l.time, l.text))
                            .color(color)
                            .size(12.0),
                    );
                }
            });
    }
}

impl eframe::App for ViewerApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.process_events(&ctx);

        if let Some(rx) = &self.firewall_rx
            && let Ok(res) = rx.try_recv()
        {
            self.firewall_rx = None;
            self.firewall_ok = firewall::rule_exists();
            match res {
                Ok(()) if self.firewall_ok => self.log(LogLevel::Success, "🛡 防火牆規則已新增"),
                Ok(()) => self.log(LogLevel::Warn, "防火牆規則似乎沒有加上（可能取消了 UAC）"),
                Err(e) => self.log(LogLevel::Error, format!("防火牆設定失敗：{e}")),
            }
        }

        if let Some(d) = &self.dds
            && let Ok(tf) = d.tf.read()
        {
            let mut f = tf.frames();
            if !f.iter().any(|x| x == "map") {
                f.insert(0, "map".into());
            }
            self.frames = f;
        }

        // Teleop input (Mapping mode only).
        let mut want = (0.0, 0.0);
        egui::Panel::left("controls")
            .resizable(true)
            .default_size(330.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("ROS 2 DDS Viewer")
                            .size(18.0)
                            .strong()
                            .color(Color32::from_rgb(0, 210, 255)),
                    );
                    ui.small("Rust 原生版 · 免安裝 ROS 2");
                    ui.add_space(6.0);
                    self.status_ui(ui);
                    ui.separator();
                    self.connection_ui(ui);
                    ui.separator();
                    if self.mode == AppMode::Mapping && self.connected {
                        want = self.teleop_ui(ui);
                        ui.separator();
                    } else if self.connected {
                        self.nav_ui(ui);
                        ui.separator();
                    }
                    self.layers_ui(ui);
                });
            });

        if self.mode == AppMode::Mapping && self.connected {
            let (focused, keys) = ctx.input(|i| {
                use egui::Key::*;
                let k = |key| if i.key_down(key) { 1.0 } else { 0.0 };
                (
                    i.focused,
                    (
                        k(ArrowUp) - k(ArrowDown),
                        k(ArrowLeft) - k(ArrowRight),
                        i.key_down(Space),
                    ),
                )
            });
            if !ctx.egui_wants_keyboard_input() {
                want.0 += keys.0;
                want.1 += keys.1;
            }
            let want = if !focused || keys.2 {
                (0.0, 0.0)
            } else {
                (want.0.clamp(-1.0, 1.0), want.1.clamp(-1.0, 1.0))
            };
            self.drive(&ctx, want);
        } else if self.teleop.active != (0.0, 0.0) {
            self.stop_teleop();
        }

        egui::Panel::right("log")
            .resizable(true)
            .default_size(300.0)
            .show(ui, |ui| self.log_ui(ui));

        egui::CentralPanel::no_frame().show(ui, |ui| {
            let amcl = self
                .amcl
                .map(|p| format!("({:.2}, {:.2}, {:.0}°)", p.x, p.y, p.yaw.to_degrees()))
                .unwrap_or_else(|| "—".into());
            let hud = format!(
                "模式：{} | 定位：{} | AMCL：{} | 巡航點：{} | 工具：{}",
                if self.mode == AppMode::Mapping {
                    "SLAM 建圖"
                } else {
                    "Nav2 導航"
                },
                if self.localized {
                    "已定位"
                } else {
                    "未定位（只顯示靜態地圖）"
                },
                amcl,
                self.waypoints.len(),
                self.tool.label()
            );
            let waypoints = self.waypoints_in_fixed();
            let picked = {
                let empty = crate::tf::TfTree::default();
                let guard = self.dds.as_ref().and_then(|d| d.tf.read().ok());
                let tf = guard.as_deref().unwrap_or(&empty);
                self.view.show(
                    ui,
                    tf,
                    &self.layers,
                    &self.vis,
                    self.localized,
                    self.tool,
                    &waypoints,
                    &hud,
                )
            };
            if let Some(p) = picked {
                self.on_picked(p.tool, p.pose);
            }
        });

        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.tool = Tool::None;
        }
    }

    fn on_exit(&mut self) {
        self.disconnect();
    }
}

/// Local wall-clock time as HH:MM:SS without pulling in a date crate.
/// Local wall-clock time: (year, month, day, hour, minute, second).
fn local_time() -> (u16, u16, u16, u16, u16, u16) {
    #[cfg(windows)]
    {
        #[repr(C)]
        struct SystemTime {
            year: u16,
            month: u16,
            dow: u16,
            day: u16,
            hour: u16,
            minute: u16,
            second: u16,
            ms: u16,
        }
        unsafe extern "system" {
            fn GetLocalTime(st: *mut SystemTime);
        }
        let mut st = SystemTime {
            year: 0,
            month: 0,
            dow: 0,
            day: 0,
            hour: 0,
            minute: 0,
            second: 0,
            ms: 0,
        };
        // SAFETY: GetLocalTime only writes into the provided struct.
        unsafe { GetLocalTime(&mut st) };
        (st.year, st.month, st.day, st.hour, st.minute, st.second)
    }
    #[cfg(not(windows))]
    {
        // UTC; only used for log stamps and file names off Windows.
        let s = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let days = s / 86_400;
        let (y, m, d) = civil_from_days(days as i64);
        (
            y as u16,
            m as u16,
            d as u16,
            ((s / 3600) % 24) as u16,
            ((s / 60) % 60) as u16,
            (s % 60) as u16,
        )
    }
}

#[cfg(not(windows))]
fn civil_from_days(z: i64) -> (i64, i64, i64) {
    // Howard Hinnant's algorithm.
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

fn chrono_like_now() -> String {
    let (_, _, _, h, m, s) = local_time();
    format!("{h:02}:{m:02}:{s:02}")
}

/// `20261211_153045`, for default map file names.
fn timestamp_for_file() -> String {
    let (y, mo, d, h, mi, s) = local_time();
    format!("{y:04}{mo:02}{d:02}_{h:02}{mi:02}{s:02}")
}

/// Turn what the user typed into the `map_url` map_saver expects: an absolute
/// path on the robot without extension (map_saver adds `.yaml` and `.pgm`).
/// A folder (ending in `/`) gets a `map_<timestamp>` file name.
pub fn resolve_map_path(input: &str, stamp: &str) -> Result<String, String> {
    let p = input.trim();
    if p.is_empty() {
        return Err("請輸入機器人上的儲存路徑，例如 /home/ros2bot/".into());
    }
    if p.starts_with('~') {
        return Err("map_saver 不會展開 ~，請輸入完整路徑，例如 /home/ros2bot/".into());
    }
    if !p.starts_with('/') {
        return Err("請輸入以 / 開頭的完整路徑（機器人上的 Linux 路徑）".into());
    }
    if p.contains('\\') {
        return Err("路徑請用 /，這是機器人（Linux）上的路徑".into());
    }
    if p.ends_with('/') {
        return Ok(format!("{p}map_{stamp}"));
    }
    let lower = p.to_ascii_lowercase();
    for ext in [".yaml", ".yml", ".pgm", ".png"] {
        if lower.ends_with(ext) {
            return Ok(p[..p.len() - ext.len()].to_owned());
        }
    }
    Ok(p.to_owned())
}

#[cfg(test)]
mod tests {
    use super::resolve_map_path as r;

    #[test]
    fn folder_gets_timestamped_name() {
        assert_eq!(
            r("/home/ros2bot/", "20261211_153045").unwrap(),
            "/home/ros2bot/map_20261211_153045"
        );
        assert_eq!(
            r("  /home/ros2bot/maps/ ", "x").unwrap(),
            "/home/ros2bot/maps/map_x"
        );
    }

    #[test]
    fn file_name_kept_and_extension_stripped() {
        assert_eq!(r("/home/ros2bot/lab", "x").unwrap(), "/home/ros2bot/lab");
        assert_eq!(
            r("/home/ros2bot/lab.yaml", "x").unwrap(),
            "/home/ros2bot/lab"
        );
        assert_eq!(
            r("/home/ros2bot/lab.PGM", "x").unwrap(),
            "/home/ros2bot/lab"
        );
    }

    #[test]
    fn rejects_unusable_paths() {
        for bad in [
            "",
            "   ",
            "~/maps/",
            "maps/lab",
            "C:\\maps\\lab",
            "/home\\x",
        ] {
            assert!(r(bad, "x").is_err(), "{bad:?} should be rejected");
        }
    }
}
