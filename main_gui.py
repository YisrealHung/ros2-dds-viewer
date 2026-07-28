"""
Standalone Windows ROS 2 DDS Viewer & Nav2 Controller (Option A).
Zero ROS 2 installation required. Features:
1. Global Costmap UNCHECKED by default on startup.
2. Real-Time Robot Footprint Visualization (/local_costmap/footprint, /global_costmap/footprint, /footprint) with Vibrant Outline & Translucent Fill
3. Ultra-Soft Translucent Costmap Opacity: Global Costmap is 10% paler/more translucent than Local Costmap.
4. Pure Static Map Initial View: BEFORE Initial 2D Pose Estimate, ONLY Static Map is visible (LiDAR, Robot Axes, Costmaps, Footprint, and Path are all HIDDEN).
5. Dynamic Map Auto-Framing: Initial top-down perspective automatically zooms and fits according to the exact physical dimensions of the Static Map.
6. Vibrant Yellow 360-Degree LiDAR LaserScan Point Cloud (Visible after localization)
7. Nav2 Real-Time Navigation Status & Event Log Box (導航成功/失敗訊息日誌)
8. 2D Pose Estimate (/initialpose for AMCL) via native CycloneDDS DataWriter
9. Nav2 Goal (/goal_pose) & Action (/navigate_to_pose) via native CycloneDDS DataWriter
10. Nav2 Multi-Point Waypoint Navigation (Waypoint Follower Queue with Auto-Advance on SUCCEEDED)
11. Nav2 Path & Plan Visualization (/plan, /path, /received_global_plan) in Vibrant Green
12. Robot Base Axes Shortened to 0.5x Original Length (0.4m)
"""

import sys
import math
import os
import subprocess
import ctypes
from datetime import datetime
import numpy as np

from PyQt6.QtCore import Qt, QTimer, QPointF
from PyQt6.QtGui import (
    QPainter, QColor, QPen, QBrush, QFont, QLinearGradient,
    QImage, QPixmap, QPolygonF, QPainterPath, QTransform
)
from PyQt6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QGridLayout,
    QLabel, QPushButton, QSpinBox, QDoubleSpinBox, QSlider, QCheckBox, QListWidget, QListWidgetItem,
    QGroupBox, QSplitter, QStatusBar, QMessageBox, QComboBox, QDialog
)

from dds_client import DDSListenerThread
from dds_publisher import DDSPublisher
from tf_tree import make_transform_matrix

class InteractionMode:
    NONE = "None"
    INITIAL_POSE = "2D Pose Estimate"
    GOAL_POSE = "Nav2 Goal"
    ADD_WAYPOINT = "Add Waypoint"


class AppMode:
    NAVIGATION = "🚀 Nav2 導航模式 (Navigation)"
    MAPPING = "🗺️ SLAM 建圖模式 (Mapping)"


class ModeSelectionDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("ROS 2 DDS Viewer - 選擇運行模式")
        self.setFixedSize(540, 310)
        self.selected_mode = AppMode.NAVIGATION

        self.setStyleSheet("""
            QDialog { background-color: #15171c; }
            QLabel { color: #FFEBD3; font-family: 'Segoe UI', sans-serif; }
            QPushButton { border-radius: 6px; padding: 12px; font-weight: bold; font-size: 13px; text-align: left; }
        """)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 20, 24, 20)

        title = QLabel("🤖 請選擇 ROS 2 系統運行模式")
        title.setStyleSheet("font-size: 17px; font-weight: bold; color: #67A2C5; margin-bottom: 2px;")
        layout.addWidget(title)

        subtitle = QLabel("軟體將根據您的選擇自動調整 UI 控制面板與姿態初始化策略：")
        subtitle.setStyleSheet("font-size: 12px; color: #8890a0; margin-bottom: 14px;")
        layout.addWidget(subtitle)

        # Nav Button
        btn_nav = QPushButton("🚀 Nav2 導航模式 (Navigation Mode)\n   └ 具備 2D Pose 定位初始化鎖定、單點目標與 Waypoint 多點巡航控制面板")
        btn_nav.setStyleSheet("""
            QPushButton {
                background-color: #172738; color: #67A2C5; border: 1px solid #295573;
            }
            QPushButton:hover {
                background-color: #1d354d; border: 1px solid #67A2C5;
            }
        """)
        btn_nav.clicked.connect(lambda: self._select_mode(AppMode.NAVIGATION))
        layout.addWidget(btn_nav)

        layout.addSpacing(8)

        # Mapping Button
        btn_map = QPushButton("🗺️ SLAM 建圖模式 (Mapping Mode)\n   └ 無須定位初始化鎖定，即時繪製 SLAM 動態地圖、雷達點雲與姿態")
        btn_map.setStyleSheet("""
            QPushButton {
                background-color: #192b25; color: #9BCEC1; border: 1px solid #235445;
            }
            QPushButton:hover {
                background-color: #213c34; border: 1px solid #9BCEC1;
            }
        """)
        btn_map.clicked.connect(lambda: self._select_mode(AppMode.MAPPING))
        layout.addWidget(btn_map)

    def _select_mode(self, mode):
        self.selected_mode = mode
        self.accept()



def occupancy_grid_to_qpixmap(grid_data: np.ndarray, layer_type: str) -> QPixmap:
    gh, gw = grid_data.shape
    rgba = np.zeros((gh, gw, 4), dtype=np.uint8)

    if layer_type == "STATIC":
        unknown_mask = (grid_data < 0) | (grid_data == 255)
        free_mask = (grid_data == 0)
        wall_mask = (grid_data >= 50) & (~unknown_mask)
        cost_mask = (grid_data > 0) & (grid_data < 50)

        rgba[unknown_mask] = [30, 35, 48, 130]      # Unknown space: translucent dark slate
        rgba[free_mask] = [55, 65, 85, 170]        # Free space: clean dark blue floor
        rgba[wall_mask] = [0, 220, 255, 240]       # Walls: bright vibrant cyan
        rgba[cost_mask, 0] = 0
        rgba[cost_mask, 1] = 160
        rgba[cost_mask, 2] = 220
        rgba[cost_mask, 3] = 180

    elif layer_type in ("GLOBAL_COSTMAP", "LOCAL_COSTMAP"):
        lethal_mask = (grid_data >= 100)
        cost_mask = (grid_data > 0) & (~lethal_mask)

        # Global Costmap is 10% paler/more translucent than Local Costmap
        if layer_type == "LOCAL_COSTMAP":
            rgba[lethal_mask] = [235, 80, 85, 140]  # Soft Muted Crimson Red (~55% opacity)
            if np.any(cost_mask):
                costs = grid_data[cost_mask].astype(np.float32) / 99.0
                rgba[cost_mask, 0] = np.clip(30 + costs * 200, 0, 255).astype(np.uint8)   # R: Ice Blue -> Soft Coral
                rgba[cost_mask, 1] = np.clip(180 - costs * 100, 0, 255).astype(np.uint8)  # G
                rgba[cost_mask, 2] = np.clip(220 - costs * 110, 0, 255).astype(np.uint8)  # B: Soft Blue -> Rose
                rgba[cost_mask, 3] = np.clip(25 + costs * 85, 0, 110).astype(np.uint8)   # Alpha 10%..43%
        else: # GLOBAL_COSTMAP
            rgba[lethal_mask] = [235, 80, 85, 115]  # Soft Muted Crimson Red (~45% opacity)
            if np.any(cost_mask):
                costs = grid_data[cost_mask].astype(np.float32) / 99.0
                rgba[cost_mask, 0] = np.clip(30 + costs * 200, 0, 255).astype(np.uint8)   # R: Ice Blue -> Soft Coral
                rgba[cost_mask, 1] = np.clip(180 - costs * 100, 0, 255).astype(np.uint8)  # G
                rgba[cost_mask, 2] = np.clip(220 - costs * 110, 0, 255).astype(np.uint8)  # B: Soft Blue -> Rose
                rgba[cost_mask, 3] = np.clip(15 + costs * 70, 0, 85).astype(np.uint8)    # Alpha 6%..33% (10% paler than local)

    image = QImage(rgba.data, gw, gh, gw * 4, QImage.Format.Format_RGBA8888)
    return QPixmap.fromImage(image)


class Viewport3D(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setMouseTracking(True)

        # Top-Down Initial Perspective
        self.view_yaw = 0.0
        self.view_pitch = 89.0
        self.view_dist = 15.0
        self.view_target = np.array([0.0, 0.0, 0.0])

        # Fixed Frame & TF State
        self.fixed_frame = "map"
        self.tf_tree = None

        # Interaction State
        self.mode = InteractionMode.NONE
        self.drag_start_ground = None
        self.drag_current_yaw = 0.0

        # User localization trigger state
        self.user_initial_pose_set = False

        # Render options & layer toggles
        self.show_grid = True
        self.show_rays = False
        self.show_static_map = True
        self.show_global_costmap = False  # UNCHECKED BY DEFAULT!
        self.show_local_costmap = True
        self.show_footprint = True
        self.show_nav_path = True
        self.point_size = 4

        self.last_mouse_pos = None

        # Data buffers
        self.laser_points = np.array([], dtype=np.float32)
        self.laser_frame_id = "laser_frame"
        self.footprint_points = np.array([], dtype=np.float32)
        self.footprint_frame_id = "base_link"
        self.nav_path_points = np.array([], dtype=np.float32)
        self.nav_path_frame_id = "map"
        self.waypoints = []
        
        self.static_map_msg = None
        self.static_map_pixmap = None

        self.global_costmap_msg = None
        self.global_costmap_pixmap = None

        self.local_costmap_msg = None
        self.local_costmap_pixmap = None

        self.on_pose_selected_cb = None

    def auto_fit_static_map(self):
        """Auto-fit 3D viewport zoom & center based on Static Map dimensions."""
        if not self.static_map_msg:
            self.view_target = np.array([0.0, 0.0, 0.0])
            self.view_dist = 15.0
        else:
            res = self.static_map_msg["resolution"]
            gh, gw = self.static_map_msg["data"].shape
            pos = self.static_map_msg["origin"]["position"]

            w_m = gw * res
            h_m = gh * res
            cx = pos[0] + w_m / 2.0
            cy = pos[1] + h_m / 2.0

            self.view_target = np.array([cx, cy, 0.0])
            self.view_dist = max(w_m, h_m) * 0.65 / math.tan(math.radians(30.0))

        self.view_yaw = 0.0
        self.view_pitch = 89.0
        self.update()

    def reset_view(self):
        self.auto_fit_static_map()

    def unproject_2d_to_ground(self, screen_pos: QPointF) -> tuple:
        w, h = float(self.width()), float(self.height())
        rad_yaw = math.radians(self.view_yaw)
        rad_pitch = math.radians(self.view_pitch)
        cos_y, sin_y = math.cos(rad_yaw), math.sin(rad_yaw)
        cos_p, sin_p = math.cos(rad_pitch), math.sin(rad_pitch)

        eye = self.view_target + np.array([
            self.view_dist * cos_p * cos_y,
            self.view_dist * cos_p * sin_y,
            self.view_dist * sin_p
        ])

        forward = self.view_target - eye
        fn = np.linalg.norm(forward)
        if fn > 0: forward /= fn
        else: forward = np.array([0, 0, -1])

        up_world = np.array([0, 1.0, 0.0]) if abs(forward[2]) > 0.99 else np.array([0, 0, 1.0])
        right = np.cross(forward, up_world)
        rn = np.linalg.norm(right)
        if rn > 0: right /= rn
        else: right = np.array([1, 0, 0])

        up = np.cross(right, forward)

        focal = (h / 2.0) / math.tan(math.radians(30.0))
        ndc_x = (screen_pos.x() - w / 2.0) / focal
        ndc_y = -(screen_pos.y() - h / 2.0) / focal

        ray_dir = ndc_x * right + ndc_y * up + forward
        rn_ray = np.linalg.norm(ray_dir)
        if rn_ray > 0: ray_dir /= rn_ray

        if abs(ray_dir[2]) < 1e-6:
            return (0.0, 0.0)

        t = -eye[2] / ray_dir[2]
        if t < 0:
            return (0.0, 0.0)

        intersect = eye + t * ray_dir
        return (intersect[0], intersect[1])

    def mousePressEvent(self, event):
        self.last_mouse_pos = event.position()
        if self.mode != InteractionMode.NONE and event.button() == Qt.MouseButton.LeftButton:
            gx, gy = self.unproject_2d_to_ground(event.position())
            self.drag_start_ground = (gx, gy)
            self.drag_current_yaw = 0.0
            self.update()

    def mouseMoveEvent(self, event):
        if self.mode != InteractionMode.NONE and self.drag_start_ground is not None:
            curr_gx, curr_gy = self.unproject_2d_to_ground(event.position())
            dx = curr_gx - self.drag_start_ground[0]
            dy = curr_gy - self.drag_start_ground[1]
            if math.hypot(dx, dy) > 0.05:
                self.drag_current_yaw = math.atan2(dy, dx)
            self.update()
            return

        if self.last_mouse_pos is None:
            return

        delta = event.position() - self.last_mouse_pos
        self.last_mouse_pos = event.position()

        if event.buttons() & Qt.MouseButton.LeftButton:
            self.view_yaw += delta.x() * 0.5
            self.view_pitch += delta.y() * 0.5
            self.view_pitch = max(-89.0, min(89.0, self.view_pitch))
            self.update()
        elif event.buttons() & (Qt.MouseButton.RightButton | Qt.MouseButton.MiddleButton):
            rad_yaw = math.radians(self.view_yaw)
            forward = np.array([-math.sin(rad_yaw), math.cos(rad_yaw), 0.0])
            right = np.array([math.cos(rad_yaw), math.sin(rad_yaw), 0.0])
            pan_speed = self.view_dist * 0.002
            self.view_target += (-right * delta.x() + forward * delta.y()) * pan_speed
            self.update()

    def mouseReleaseEvent(self, event):
        if self.mode != InteractionMode.NONE and self.drag_start_ground is not None and event.button() == Qt.MouseButton.LeftButton:
            gx, gy = self.drag_start_ground
            yaw = self.drag_current_yaw
            if self.on_pose_selected_cb:
                self.on_pose_selected_cb(self.mode, gx, gy, yaw)
            self.drag_start_ground = None
            self.update()

        self.last_mouse_pos = None

    def wheelEvent(self, event):
        delta = event.angleDelta().y()
        zoom_factor = 0.9 if delta > 0 else 1.1
        self.view_dist = max(1.0, min(100.0, self.view_dist * zoom_factor))
        self.update()

    def project_3d_to_2d(self, pts_3d: np.ndarray, width: float, height: float) -> tuple:
        if len(pts_3d) == 0:
            return np.array([]), np.array([]), np.array([])

        rad_yaw = math.radians(self.view_yaw)
        rad_pitch = math.radians(self.view_pitch)
        cos_y, sin_y = math.cos(rad_yaw), math.sin(rad_yaw)
        cos_p, sin_p = math.cos(rad_pitch), math.sin(rad_pitch)

        eye = self.view_target + np.array([
            self.view_dist * cos_p * cos_y,
            self.view_dist * cos_p * sin_y,
            self.view_dist * sin_p
        ])

        forward = self.view_target - eye
        fn = np.linalg.norm(forward)
        if fn > 0: forward /= fn
        else: forward = np.array([0, 0, -1])

        up_world = np.array([0, 1.0, 0.0]) if abs(forward[2]) > 0.99 else np.array([0, 0, 1.0])
        right = np.cross(forward, up_world)
        rn = np.linalg.norm(right)
        if rn > 0: right /= rn
        else: right = np.array([1, 0, 0])

        up = np.cross(right, forward)

        rel_pts = pts_3d - eye
        cam_x = rel_pts @ right
        cam_y = rel_pts @ up
        cam_z = rel_pts @ forward

        valid_mask = cam_z > 0.01
        if not np.any(valid_mask):
            return np.array([]), np.array([]), np.array([])

        cx = cam_x[valid_mask]
        cy = cam_y[valid_mask]
        cz = cam_z[valid_mask]

        focal = (height / 2.0) / math.tan(math.radians(30.0))
        screen_x = width / 2.0 + (cx / cz) * focal
        screen_y = height / 2.0 - (cy / cz) * focal

        return screen_x, screen_y, cz

    def paintEvent(self, event):
        """
        STRICT LAYER STACKING ORDER (BOTTOM TO TOP):
        1. Ground Grid
        2. 靜態地圖 (Static Map - /map) -> ALWAYS VISIBLE
        --- BEFORE INITIAL POSE IS SET: ALL OTHER LAYERS ARE HIDDEN! ---
        3. 全局地圖 (Global Costmap Translucent 6%..33%)
        4. 局部地圖 (Local Costmap Translucent 10%..43%)
        5. Nav2 規劃路徑 (Nav2 Path / Plan)
        6. 光達掃描 (LaserScan Points - YELLOW)
        7. 機器人 Footprint 多邊形 (/local_costmap/footprint) -> z_offset = 0.038
        8. 機器人座標 (Robot Base Link Axes 0.4m Shortened)
        9. Interactive overlays (Waypoints, Pose Picker Gizmo, HUD)
        """
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        w, h = float(self.width()), float(self.height())

        # STRICT OPERATOR LOCALIZATION: Strictly require user manual 2D pose input before unlocking extra layers!
        is_localized = self.user_initial_pose_set

        # Background
        bg_grad = QLinearGradient(0, 0, 0, h)
        bg_grad.setColorAt(0.0, QColor(22, 24, 30))
        bg_grad.setColorAt(1.0, QColor(12, 13, 16))
        painter.fillRect(self.rect(), bg_grad)

        # 1. Ground Grid
        if self.show_grid:
            self.draw_grid(painter, w, h)

        # 2. [Bottom Layer] 靜態地圖 (Static Map) - ALWAYS VISIBLE!
        if self.show_static_map and self.static_map_pixmap is not None and self.static_map_msg is not None:
            self.draw_map_quad(painter, w, h, self.static_map_msg, self.static_map_pixmap, z_offset=0.00)

        # ONLY RENDER ROBOT AXES, LIDAR, FOOTPRINT, COSTMAPS, AND PATH AFTER INITIAL POSE IS ESTABLISHED!
        if is_localized:
            # 3. 全局地圖 (Global Costmap Translucent 6%..33% - 10% Paler than Local)
            if self.show_global_costmap and self.global_costmap_pixmap is not None and self.global_costmap_msg is not None:
                self.draw_map_quad(painter, w, h, self.global_costmap_msg, self.global_costmap_pixmap, z_offset=0.01)

            # 4. 局部地圖 (Local Costmap Translucent 10%..43%)
            if self.show_local_costmap and self.local_costmap_pixmap is not None and self.local_costmap_msg is not None:
                self.draw_map_quad(painter, w, h, self.local_costmap_msg, self.local_costmap_pixmap, z_offset=0.02)

            # 5. Nav2 規劃路徑 (/path, /plan GREEN)
            if self.show_nav_path and len(self.nav_path_points) > 0:
                self.draw_nav_path(painter, w, h, z_offset=0.035)

            # 6. 光達掃描 (LaserScan Points YELLOW)
            if len(self.laser_points) > 0:
                self.draw_laser_points(painter, w, h, z_offset=0.03)

            # 7. 機器人 Footprint 多邊形 (/local_costmap/footprint) - z_offset = 0.038
            if self.show_footprint and len(self.footprint_points) >= 3:
                self.draw_footprint(painter, w, h, z_offset=0.038)

            # 8. 機器人座標 (Robot Base Axes 0.4m Shortened)
            self.draw_axes(painter, w, h, z_offset=0.04)

        # 9. Interactive Overlays
        self.draw_waypoints_and_path(painter, w, h)
        if self.drag_start_ground is not None:
            self.draw_pose_picker_gizmo(painter, w, h)
        self.draw_hud(painter, w, h, is_localized=is_localized)

    def draw_grid(self, painter: QPainter, w: float, h: float):
        grid_lines = []
        grid_size = 10.0
        step = 1.0
        for x in np.arange(-grid_size, grid_size + step, step):
            grid_lines.extend([[x, -grid_size, 0.0], [x, grid_size, 0.0]])
        for y in np.arange(-grid_size, grid_size + step, step):
            grid_lines.extend([[-grid_size, y, 0.0], [grid_size, y, 0.0]])

        grid_pts = np.array(grid_lines, dtype=np.float32)
        if self.tf_tree:
            grid_pts = self.tf_tree.transform_points(grid_pts, target_frame=self.fixed_frame, source_frame="map")

        sx, sy, _ = self.project_3d_to_2d(grid_pts, w, h)

        painter.setPen(QPen(QColor(50, 55, 68), 1, Qt.PenStyle.DashLine))
        for i in range(0, len(sx) - 1, 2):
            if i + 1 < len(sx):
                painter.drawLine(QPointF(sx[i], sy[i]), QPointF(sx[i+1], sy[i+1]))

    def draw_axes(self, painter: QPainter, w: float, h: float, z_offset: float = 0.04):
        axes_pts = np.array([
            [0, 0, z_offset], [0.2, 0, z_offset],
            [0, 0, z_offset], [0, 0.2, z_offset],
            [0, 0, z_offset], [0, 0, 0.2 + z_offset]
        ], dtype=np.float32)

        if self.tf_tree:
            axes_pts = self.tf_tree.transform_points(axes_pts, target_frame=self.fixed_frame, source_frame="base_link")

        sx, sy, _ = self.project_3d_to_2d(axes_pts, w, h)
        if len(sx) == 6:
            painter.setPen(QPen(QColor(255, 90, 90), 2))
            painter.drawLine(QPointF(sx[0], sy[0]), QPointF(sx[1], sy[1]))
            painter.setPen(QPen(QColor(155, 206, 193), 2))
            painter.drawLine(QPointF(sx[2], sy[2]), QPointF(sx[3], sy[3]))
            painter.setPen(QPen(QColor(103, 162, 197), 2))
            painter.drawLine(QPointF(sx[4], sy[4]), QPointF(sx[5], sy[5]))

    def draw_map_quad(self, painter: QPainter, w: float, h: float, map_msg: dict, pixmap: QPixmap, z_offset: float = 0.0):
        res = map_msg["resolution"]
        gh, gw = map_msg["data"].shape
        pos = map_msg["origin"]["position"]
        ori = map_msg["origin"].get("orientation", (0, 0, 0, 1))
        map_frame = map_msg.get("header", {}).get("frame_id", "map")

        M_origin = make_transform_matrix(pos, ori)
        pw, ph = float(pixmap.width()), float(pixmap.height())

        sub_divs = 4 if gw >= 100 else 2
        sub_w_cells = gw / sub_divs
        sub_h_cells = gh / sub_divs

        pw_tile = pw / sub_divs
        ph_tile = ph / sub_divs

        for ix in range(sub_divs):
            for iy in range(sub_divs):
                x0 = (ix * sub_w_cells) * res
                x1 = ((ix + 1) * sub_w_cells) * res
                y0 = (iy * sub_h_cells) * res
                y1 = ((iy + 1) * sub_h_cells) * res

                sub_local_corners = np.array([
                    [x0, y0, z_offset, 1.0],
                    [x1, y0, z_offset, 1.0],
                    [x1, y1, z_offset, 1.0],
                    [x0, y1, z_offset, 1.0]
                ], dtype=np.float64)

                sub_corners_map_frame = (M_origin @ sub_local_corners.T).T[:, :3]

                if self.tf_tree and map_frame != self.fixed_frame:
                    sub_world_corners = self.tf_tree.transform_points(sub_corners_map_frame, target_frame=self.fixed_frame, source_frame=map_frame)
                else:
                    sub_world_corners = sub_corners_map_frame

                sx, sy, _ = self.project_3d_to_2d(sub_world_corners, w, h)
                if len(sx) == 4:
                    px0 = float(ix * pw_tile)
                    py0 = float(iy * ph_tile)

                    src_poly = QPolygonF([
                        QPointF(px0, py0),
                        QPointF(px0 + pw_tile, py0),
                        QPointF(px0 + pw_tile, py0 + ph_tile),
                        QPointF(px0, py0 + ph_tile)
                    ])

                    dst_poly = QPolygonF([
                        QPointF(sx[0], sy[0]),
                        QPointF(sx[1], sy[1]),
                        QPointF(sx[2], sy[2]),
                        QPointF(sx[3], sy[3])
                    ])

                    transform = QTransform()
                    if QTransform.quadToQuad(src_poly, dst_poly, transform):
                        painter.save()
                        painter.setTransform(transform, combine=True)
                        painter.drawPixmap(0, 0, pixmap)
                        painter.restore()

    def draw_laser_points(self, painter: QPainter, w: float, h: float, z_offset: float = 0.03):
        pts = self.laser_points.copy()
        if self.tf_tree:
            pts = self.tf_tree.transform_points(pts, target_frame=self.fixed_frame, source_frame=self.laser_frame_id)

        pts[:, 2] = z_offset

        sx, sy, _ = self.project_3d_to_2d(pts, w, h)
        if len(sx) == 0:
            return

        dists = np.linalg.norm(pts[:, :2], axis=1)
        for x, y, d in zip(sx, sy, dists):
            norm_d = min(1.0, d / 6.0)
            red_val = 255
            green_val = int(220 + 35 * (1.0 - norm_d))
            blue_val = int(20 * (1.0 - norm_d))
            color = QColor(red_val, green_val, blue_val, 240)

            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QBrush(color))
            painter.drawEllipse(QPointF(x, y), self.point_size, self.point_size)

    def draw_footprint(self, painter: QPainter, w: float, h: float, z_offset: float = 0.038):
        has_real_fp = (self.footprint_points is not None and len(self.footprint_points) >= 3)
        
        if has_real_fp:
            pts = self.footprint_points.copy()
            src_frame = self.footprint_frame_id
        else:
            # Fallback: Draw standard 0.44m x 0.36m chassis box in base_link frame
            pts = np.array([
                [-0.22, -0.18, 0.0],
                [ 0.22, -0.18, 0.0],
                [ 0.22,  0.18, 0.0],
                [-0.22,  0.18, 0.0]
            ], dtype=np.float32)
            src_frame = "base_link"

        if self.tf_tree:
            pts = self.tf_tree.transform_points(pts, target_frame=self.fixed_frame, source_frame=src_frame)

        pts[:, 2] += z_offset

        sx, sy, _ = self.project_3d_to_2d(pts, w, h)
        if len(sx) < 3:
            return

        poly = QPolygonF()
        for x, y in zip(sx, sy):
            poly.append(QPointF(x, y))

        # Render translucent filled footprint polygon with a vibrant pastel teal outline
        painter.setPen(QPen(QColor(155, 206, 193, 240), 2.5, Qt.PenStyle.SolidLine))
        painter.setBrush(QBrush(QColor(155, 206, 193, 60)))
        painter.drawPolygon(poly)

    def draw_nav_path(self, painter: QPainter, w: float, h: float, z_offset: float = 0.035):
        pts = self.nav_path_points.copy()
        if len(pts) == 0:
            return

        if self.tf_tree:
            pts = self.tf_tree.transform_points(pts, target_frame=self.fixed_frame, source_frame=self.nav_path_frame_id)

        pts[:, 2] = z_offset

        sx, sy, _ = self.project_3d_to_2d(pts, w, h)
        if len(sx) < 2:
            return

        path_pen = QPen(QColor(40, 230, 80, 230), 4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
        painter.setPen(path_pen)

        path_poly = QPolygonF()
        for x, y in zip(sx, sy):
            path_poly.append(QPointF(x, y))
        painter.drawPolyline(path_poly)

        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(QColor(60, 255, 120, 240)))
        step = max(1, len(sx) // 30)
        for i in range(0, len(sx), step):
            painter.drawEllipse(QPointF(sx[i], sy[i]), 3, 3)

    def draw_waypoints_and_path(self, painter: QPainter, w: float, h: float):
        if len(self.waypoints) == 0:
            return

        wpt_pts = np.array([[wp["x"], wp["y"], 0.05] for wp in self.waypoints], dtype=np.float32)
        sx, sy, _ = self.project_3d_to_2d(wpt_pts, w, h)

        if len(sx) != len(self.waypoints):
            return

        path_pen = QPen(QColor(0, 210, 255, 180), 2, Qt.PenStyle.DashDotLine)
        painter.setPen(path_pen)
        for i in range(len(sx) - 1):
            painter.drawLine(QPointF(sx[i], sy[i]), QPointF(sx[i+1], sy[i+1]))

        for idx, (x_sc, y_sc, wp) in enumerate(zip(sx, sy, self.waypoints)):
            painter.setPen(QPen(QColor(255, 255, 255), 2))
            painter.setBrush(QBrush(QColor(0, 180, 255, 220)))
            painter.drawEllipse(QPointF(x_sc, y_sc), 12, 12)

            painter.setPen(QColor(255, 255, 255))
            painter.setFont(QFont("Segoe UI", 9, QFont.Weight.Bold))
            painter.drawText(int(x_sc - 6), int(y_sc + 4), f"{idx+1}")

            arrow_end = np.array([[wp["x"] + 0.6 * math.cos(wp["yaw"]), wp["y"] + 0.6 * math.sin(wp["yaw"]), 0.05]], dtype=np.float32)
            ax, ay, _ = self.project_3d_to_2d(arrow_end, w, h)
            if len(ax) > 0:
                painter.setPen(QPen(QColor(255, 200, 0), 2))
                painter.drawLine(QPointF(x_sc, y_sc), QPointF(ax[0], ay[0]))

    def draw_pose_picker_gizmo(self, painter: QPainter, w: float, h: float):
        gx, gy = self.drag_start_ground
        yaw = self.drag_current_yaw

        start_pt = np.array([[gx, gy, 0.05]], dtype=np.float32)
        end_pt = np.array([[gx + 0.9 * math.cos(yaw), gy + 0.9 * math.sin(yaw), 0.05]], dtype=np.float32)

        sx1, sy1, _ = self.project_3d_to_2d(start_pt, w, h)
        sx2, sy2, _ = self.project_3d_to_2d(end_pt, w, h)

        if len(sx1) > 0 and len(sx2) > 0:
            if self.mode == InteractionMode.INITIAL_POSE:
                color = QColor(60, 220, 100)
            elif self.mode == InteractionMode.GOAL_POSE:
                color = QColor(255, 70, 70)
            else:
                color = QColor(0, 210, 255)

            painter.setPen(QPen(color, 2, Qt.PenStyle.DashLine))
            painter.setBrush(QBrush(QColor(color.red(), color.green(), color.blue(), 50)))
            painter.drawEllipse(QPointF(sx1[0], sy1[0]), 16, 16)

            painter.setPen(QPen(color, 3))
            painter.drawLine(QPointF(sx1[0], sy1[0]), QPointF(sx2[0], sy2[0]))

    def draw_hud(self, painter: QPainter, w: float, h: float, is_localized: bool = True):
        painter.setPen(QColor(180, 190, 210))
        painter.setFont(QFont("Consolas", 9))
        mode_str = f"Mode: [{self.mode.upper()}]" if self.mode != InteractionMode.NONE else "Mode: [TOP-DOWN 2D / 3D ORBIT]"
        loc_str = "LOCALIZED (已完成 2D Pose 定位)" if is_localized else "UNLOCALIZED (僅顯示靜態地圖，請畫出初始位置與方位)"
        hud_text = (
            f"Fixed Frame: [{self.fixed_frame}] | {mode_str} | Status: [{loc_str}]\n"
            f"View Angle: Yaw {self.view_yaw:.1f}° | Pitch {self.view_pitch:.1f}° | Center: ({self.view_target[0]:.1f}, {self.view_target[1]:.1f})\n"
            f"Waypoints: {len(self.waypoints)} | Laser Points: {'HIDDEN (未定位)' if not is_localized else len(self.laser_points)} | Footprint: {'HIDDEN' if not is_localized else f'{len(self.footprint_points)} pts'}\n"
            f"Layers Active: Static Map (ON) | Footprint ({'ON' if is_localized and self.show_footprint else 'OFF'}) | LaserScan ({'ON' if is_localized else 'HIDDEN'}) | Robot Axes ({'ON' if is_localized else 'HIDDEN'})"
        )
        painter.drawText(15, 25, hud_text)


class MainWindow(QMainWindow):
    def __init__(self, initial_mode: str = AppMode.NAVIGATION):
        super().__init__()
        self.setWindowTitle("ROS 2 DDS Viewer & Nav2 Controller (Standalone Windows)")
        self.resize(1350, 850)

        self.app_mode = initial_mode
        self.dds_thread = None
        self.dds_pub = DDSPublisher(domain_id=0)

        self.nav_queue = []
        self.current_wpt_index = -1
        self.map_auto_fitted = False

        # ── Teleop State ─────────────────────────────────────────────────────
        self.current_linear_speed = 0.35
        self.current_angular_speed = 0.50
        self.active_cmd_vel = (0.0, 0.0)
        self.teleop_timer = QTimer(self)
        self.teleop_timer.timeout.connect(self._send_teleop_tick)

        # ── Localization & Navigation State ─────────────────────────────────
        self._last_status_code = -1     # Dedup guard to avoid spamming same status in log
        self.amcl_pose_received = False # True once /amcl_pose is received from robot
        # ─────────────────────────────────────────────────────────────────────

        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setup_ui()
        self.setup_timer()
        self.apply_app_mode(self.app_mode)
        self.toggle_dds_listener()

    def showEvent(self, event):
        super().showEvent(event)
        self.activateWindow()
        self.setFocus()

    def _on_linear_speed_changed(self, val: float):
        self.current_linear_speed = val

    def _on_angular_speed_changed(self, val: float):
        self.current_angular_speed = val

    def set_teleop_cmd(self, linear_ratio: float, angular_ratio: float):
        lin_speed = getattr(self, 'current_linear_speed', 0.40) * linear_ratio
        ang_speed = getattr(self, 'current_angular_speed', 0.50) * angular_ratio
        self.active_cmd_vel = (lin_speed, ang_speed)
        self._teleop_release_ticks = 4  # Ensure at least 400ms duration for mouse clicks/taps
        if not self.teleop_timer.isActive():
            self.teleop_timer.start(100)
        self._send_teleop_tick()

    def stop_teleop_cmd(self, force: bool = False):
        if not force and hasattr(self, '_teleop_release_ticks') and self._teleop_release_ticks > 0:
            return
        self._teleop_release_ticks = 0
        self.active_cmd_vel = (0.0, 0.0)
        if self.dds_pub:
            self.dds_pub.publish_cmd_vel(0.0, 0.0)
        self.teleop_timer.stop()

    def _send_teleop_tick(self):
        if self.app_mode != AppMode.MAPPING:
            self.stop_teleop_cmd(force=True)
            return
        lx, az = self.active_cmd_vel
        if self.dds_pub:
            self.dds_pub.publish_cmd_vel(lx, az)
        if hasattr(self, '_teleop_release_ticks') and self._teleop_release_ticks > 0:
            self._teleop_release_ticks -= 1

    def keyPressEvent(self, event):
        if self.app_mode == AppMode.MAPPING:
            txt = event.text().lower()
            key = event.key()
            if txt == 'i' or key == Qt.Key.Key_I:
                self.set_teleop_cmd(linear_ratio=1.0, angular_ratio=0.0)
                event.accept()
                return
            elif txt == ',' or key == Qt.Key.Key_Comma:
                self.set_teleop_cmd(linear_ratio=-1.0, angular_ratio=0.0)
                event.accept()
                return
            elif txt == 'j' or key == Qt.Key.Key_J:
                self.set_teleop_cmd(linear_ratio=0.0, angular_ratio=1.0)
                event.accept()
                return
            elif txt == 'l' or key == Qt.Key.Key_L:
                self.set_teleop_cmd(linear_ratio=0.0, angular_ratio=-1.0)
                event.accept()
                return
            elif txt == 'u' or key == Qt.Key.Key_U:
                self.set_teleop_cmd(linear_ratio=1.0, angular_ratio=-1.0)
                event.accept()
                return
            elif txt == 'o' or key == Qt.Key.Key_O:
                self.set_teleop_cmd(linear_ratio=1.0, angular_ratio=1.0)
                event.accept()
                return
            elif txt == 'm' or key == Qt.Key.Key_M:
                self.set_teleop_cmd(linear_ratio=-1.0, angular_ratio=1.0)
                event.accept()
                return
            elif txt == '.' or key == Qt.Key.Key_Period:
                self.set_teleop_cmd(linear_ratio=-1.0, angular_ratio=-1.0)
                event.accept()
                return
            elif txt in ('k', ' ') or key in (Qt.Key.Key_K, Qt.Key.Key_Space):
                self.stop_teleop_cmd(force=True)
                event.accept()
                return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if self.app_mode == AppMode.MAPPING:
            if not event.isAutoRepeat():
                txt = event.text().lower()
                key = event.key()
                if txt in ('i', ',', 'j', 'l', 'u', 'o', 'm', '.') or key in (
                    Qt.Key.Key_I, Qt.Key.Key_Comma, Qt.Key.Key_J, Qt.Key.Key_L,
                    Qt.Key.Key_U, Qt.Key.Key_O, Qt.Key.Key_M, Qt.Key.Key_Period
                ):
                    self.stop_teleop_cmd()
                    event.accept()
                    return
        super().keyReleaseEvent(event)

    def on_app_mode_changed(self, mode_text: str):
        self.apply_app_mode(mode_text)

    def apply_app_mode(self, mode: str):
        self.app_mode = mode

        self.combo_app_mode.blockSignals(True)
        idx = self.combo_app_mode.findText(mode)
        if idx >= 0:
            self.combo_app_mode.setCurrentIndex(idx)
        self.combo_app_mode.blockSignals(False)

        if mode == AppMode.MAPPING:
            # 🗺️ SLAM Mapping mode: Hide navigation UI panels & auto-unlock initial pose lock
            self.title_lbl.setText("ROS 2 DDS & SLAM Controller")
            self.teleop_box.setVisible(True)
            self.nav_tools_box.setVisible(False)
            self.wpt_box.setVisible(False)
            self.viewport.user_initial_pose_set = True

            # Enable layer checkboxes for dynamic visual updates
            self.chk_footprint.setEnabled(True)
            self.chk_global_costmap.setEnabled(True)
            self.chk_local_costmap.setEnabled(True)
            self.chk_nav_path.setEnabled(True)

            self.lbl_nav_status.setText("🗺️ [SLAM 建圖模式] 動態地圖與雷達點雲實時更新中 (支援 /cmd_vel 操控)")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 12px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #1c2e27; color: #9BCEC1; border: 1px solid #28a745;
            """)
            self.add_log_message("系統已切換至 🗺️ SLAM 建圖模式 (開啟 /cmd_vel 控制面板，自動開啟全圖層實時繪製)", "#9BCEC1")

        else: # 🚀 AppMode.NAVIGATION
            self.title_lbl.setText("ROS 2 DDS & Nav2 Controller")
            self.teleop_box.setVisible(False)
            self.stop_teleop_cmd()
            self.nav_tools_box.setVisible(True)
            self.wpt_box.setVisible(True)

            # Enforce localization lock state
            self._update_initial_localization_lock(self.viewport.user_initial_pose_set)
            self.add_log_message("系統已切換至 🚀 Nav2 導航模式 (顯示 2D Pose & Waypoint 多點巡航控制面板)", "#67A2C5")

        self.update_ui_state()



    def _update_initial_localization_lock(self, is_completed: bool):
        """
        Enforce startup safety lock.
        Until initial pose is set: only static map is shown, and all other buttons are disabled (grey).
        """
        self.viewport.user_initial_pose_set = is_completed

        if not is_completed:
            # Disable (grey out) all non-initial-pose buttons with pastel muted tone
            grey_style = "background-color: #2e333e; color: #666d7d; border: 1px solid #232730; font-weight: bold; border-radius: 5px;"
            self.btn_mode_goal_pose.setEnabled(False)
            self.btn_mode_goal_pose.setStyleSheet(grey_style)

            self.btn_mode_add_wpt.setEnabled(False)
            self.btn_mode_add_wpt.setStyleSheet(grey_style)

            self.btn_cancel_nav.setEnabled(False)
            self.btn_cancel_nav.setStyleSheet(grey_style)

            self.btn_clear_wpt.setEnabled(False)
            self.btn_clear_wpt.setStyleSheet(grey_style)

            self.btn_start_wpt_following.setEnabled(False)
            self.btn_start_wpt_following.setStyleSheet(grey_style)

            self.btn_start_through_poses.setEnabled(False)
            self.btn_start_through_poses.setStyleSheet(grey_style)

            # Disable non-static-map layer checkboxes
            self.chk_footprint.setEnabled(False)
            self.chk_global_costmap.setEnabled(False)
            self.chk_local_costmap.setEnabled(False)
            self.chk_nav_path.setEnabled(False)

            # Ensure 2D Pose Estimate is enabled with Pastel Teal (#9BCEC1)
            self.btn_mode_init_pose.setEnabled(True)
            self.btn_mode_init_pose.setStyleSheet("background-color: #9BCEC1; color: #1a2926; font-weight: bold; border-radius: 5px; padding: 6px;")

            self.lbl_nav_status.setText("🔒 [LOCKED] 請點擊 2D Pose Estimate 完成機器人初始定位")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 12px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #3d322a; color: #FFEBD3; border: 1px solid #FFB6A6;
            """)
        else:
            # Unlock all buttons and apply elegant Pastel Palette (#9BCEC1, #FFEBD3, #67A2C5, #FFB6A6)
            self.btn_mode_init_pose.setEnabled(True)
            self.btn_mode_init_pose.setStyleSheet("background-color: #9BCEC1; color: #1a2926; font-weight: bold; border-radius: 5px; padding: 6px;")

            self.btn_mode_goal_pose.setEnabled(True)
            self.btn_mode_goal_pose.setStyleSheet("background-color: #FFEBD3; color: #3b3024; font-weight: bold; border-radius: 5px; padding: 6px;")

            self.btn_mode_add_wpt.setEnabled(True)
            self.btn_mode_add_wpt.setStyleSheet("background-color: #67A2C5; color: #ffffff; font-weight: bold; border-radius: 5px; padding: 6px;")

            self.btn_cancel_nav.setEnabled(True)
            self.btn_cancel_nav.setStyleSheet("background-color: #FFB6A6; color: #3d1c16; font-weight: bold; border-radius: 5px; padding: 6px;")

            self.btn_clear_wpt.setEnabled(True)
            self.btn_clear_wpt.setStyleSheet("background-color: #3c4250; color: #FFEBD3; border-radius: 5px; padding: 6px;")

            self.btn_start_wpt_following.setEnabled(True)
            self.btn_start_wpt_following.setStyleSheet("background-color: #67A2C5; color: #ffffff; font-size: 12px; font-weight: bold; border-radius: 5px; padding: 8px;")

            self.btn_start_through_poses.setEnabled(True)
            self.btn_start_through_poses.setStyleSheet("background-color: #9BCEC1; color: #1a2926; font-size: 12px; font-weight: bold; border-radius: 5px; padding: 8px;")

            self.chk_footprint.setEnabled(True)
            self.chk_global_costmap.setEnabled(True)
            self.chk_local_costmap.setEnabled(True)
            self.chk_nav_path.setEnabled(True)

            self.lbl_nav_status.setText("📍 [LOCALIZED] 已完成初始定位，功能已解鎖！")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 13px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #213a34; color: #9BCEC1; border: 1px solid #9BCEC1;
            """)

    def _on_amcl_pose_check_timeout(self):
        """Prompt operator if /amcl_pose was not received automatically after 8 seconds."""
        if self.app_mode == AppMode.MAPPING:
            return
        if not self.amcl_pose_received and not getattr(self.viewport, 'user_initial_pose_set', False):
            self.lbl_nav_status.setText("[UNLOCALIZED] 📍 未讀取到 /amcl_pose，請點擊 2D Pose Estimate 手動設定")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 12px; font-weight: bold; padding: 6px; border-radius: 4px;
                background-color: #382c15; color: #ffc107; border: 1px solid #ff9500;
            """)
            self.add_log_message(
                "💡 [提示] 未偵測到 /amcl_pose 數據。請操作員點擊「📍 2D Pose Estimate」在地圖畫出機器人初始位置。",
                "#ffb030"
            )


    def setup_ui(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #15171c; }
            QWidget { color: #FFEBD3; font-family: 'Segoe UI', sans-serif; font-size: 13px; }
            QGroupBox { font-weight: bold; border: 1px solid #2d323e; border-radius: 6px; margin-top: 8px; padding-top: 10px; background-color: #1c1f26; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; color: #67A2C5; font-size: 13px; }
            QPushButton { background-color: #67A2C5; color: white; border-radius: 5px; padding: 6px 12px; font-weight: bold; }
            QPushButton:disabled { background-color: #2e333e; color: #666d7d; border: 1px solid #232730; }
            QPushButton:hover { opacity: 0.9; }
            QListWidget { background-color: #15171c; border: 1px solid #2d323e; border-radius: 4px; color: #FFEBD3; }
            QSpinBox, QComboBox { background-color: #1c1f26; border: 1px solid #2d323e; border-radius: 4px; padding: 3px; color: #9BCEC1; font-weight: bold; }
            QCheckBox { color: #FFEBD3; }
            QCheckBox:disabled { color: #555a66; }
            QCheckBox::indicator { width: 16px; height: 16px; }
        """)

        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QHBoxLayout(main_widget)
        main_layout.setContentsMargins(10, 10, 10, 10)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        main_layout.addWidget(splitter)

        # ================= LEFT SIDEBAR =================
        sidebar = QWidget()
        sidebar_layout = QVBoxLayout(sidebar)
        sidebar_layout.setContentsMargins(0, 0, 10, 0)
        sidebar.setMaximumWidth(360)

        # Header Title
        self.title_lbl = QLabel("ROS 2 DDS & Nav2 Controller")
        self.title_lbl.setStyleSheet("font-size: 17px; font-weight: bold; color: #00d2ff;")
        subtitle_lbl = QLabel("Standalone Windows LAN Tool (No ROS Install)")
        subtitle_lbl.setStyleSheet("font-size: 11px; color: #8890a0; margin-bottom: 6px;")
        sidebar_layout.addWidget(self.title_lbl)
        sidebar_layout.addWidget(subtitle_lbl)

        # Teleop Keyboard & Control Box (Embedded in SLAM mode below title)
        self.teleop_box = QGroupBox("🎮 Teleop Control (/cmd_vel 鍵盤操控)")
        teleop_layout = QVBoxLayout(self.teleop_box)

        # Speed Config Row
        speed_row = QHBoxLayout()
        speed_row.addWidget(QLabel("線速:"))
        self.spin_linear_speed = QDoubleSpinBox()
        self.spin_linear_speed.setRange(0.05, 2.0)
        self.spin_linear_speed.setSingleStep(0.05)
        self.spin_linear_speed.setValue(self.current_linear_speed)
        self.spin_linear_speed.setSuffix(" m/s")
        self.spin_linear_speed.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.spin_linear_speed.valueChanged.connect(self._on_linear_speed_changed)
        speed_row.addWidget(self.spin_linear_speed)

        speed_row.addWidget(QLabel("角速:"))
        self.spin_angular_speed = QDoubleSpinBox()
        self.spin_angular_speed.setRange(0.1, 3.0)
        self.spin_angular_speed.setSingleStep(0.1)
        self.spin_angular_speed.setValue(self.current_angular_speed)
        self.spin_angular_speed.setSuffix(" rad/s")
        self.spin_angular_speed.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.spin_angular_speed.valueChanged.connect(self._on_angular_speed_changed)
        speed_row.addWidget(self.spin_angular_speed)
        teleop_layout.addLayout(speed_row)

        # Grid Layout for 3x3 direction buttons
        grid = QGridLayout()
        grid.setSpacing(4)

        btn_fl = QPushButton("↖ 左前 (u)")
        btn_fwd = QPushButton("⬆ 前進 (i)")
        btn_fr = QPushButton("↗ 右前 (o)")

        btn_rot_l = QPushButton("⟲ 左轉 (j)")
        btn_stop = QPushButton("🛑 煞車 (k)")
        btn_rot_r = QPushButton("⟳ 右轉 (l)")

        btn_bl = QPushButton("↙ 左後 (m)")
        btn_rev = QPushButton("⬇ 後退 (,) ")
        btn_br = QPushButton("↘ 右後 (.)")

        btn_style = "QPushButton { background-color: #243444; color: #FFEBD3; font-weight: bold; padding: 7px 2px; font-size: 11px; border-radius: 4px; } QPushButton:hover { background-color: #32475c; } QPushButton:pressed { background-color: #67A2C5; color: white; }"
        btn_stop_style = "QPushButton { background-color: #8c242b; color: white; font-weight: bold; padding: 7px 2px; font-size: 11px; border-radius: 4px; } QPushButton:hover { background-color: #a82e36; }"

        for btn in [btn_fl, btn_fwd, btn_fr, btn_rot_l, btn_rot_r, btn_bl, btn_rev, btn_br]:
            btn.setStyleSheet(btn_style)
            btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        btn_stop.setStyleSheet(btn_stop_style)
        btn_stop.setFocusPolicy(Qt.FocusPolicy.NoFocus)

        # Button signals
        btn_fwd.pressed.connect(lambda: self.set_teleop_cmd(1.0, 0.0))
        btn_fwd.released.connect(self.stop_teleop_cmd)

        btn_rev.pressed.connect(lambda: self.set_teleop_cmd(-1.0, 0.0))
        btn_rev.released.connect(self.stop_teleop_cmd)

        btn_rot_l.pressed.connect(lambda: self.set_teleop_cmd(0.0, 1.0))
        btn_rot_l.released.connect(self.stop_teleop_cmd)

        btn_rot_r.pressed.connect(lambda: self.set_teleop_cmd(0.0, -1.0))
        btn_rot_r.released.connect(self.stop_teleop_cmd)

        btn_fl.pressed.connect(lambda: self.set_teleop_cmd(1.0, -1.0))
        btn_fl.released.connect(self.stop_teleop_cmd)

        btn_fr.pressed.connect(lambda: self.set_teleop_cmd(1.0, 1.0))
        btn_fr.released.connect(self.stop_teleop_cmd)

        btn_bl.pressed.connect(lambda: self.set_teleop_cmd(-1.0, 1.0))
        btn_bl.released.connect(self.stop_teleop_cmd)

        btn_br.pressed.connect(lambda: self.set_teleop_cmd(-1.0, -1.0))
        btn_br.released.connect(self.stop_teleop_cmd)

        btn_stop.clicked.connect(lambda: self.stop_teleop_cmd(force=True))

        grid.addWidget(btn_fl, 0, 0)
        grid.addWidget(btn_fwd, 0, 1)
        grid.addWidget(btn_fr, 0, 2)

        grid.addWidget(btn_rot_l, 1, 0)
        grid.addWidget(btn_stop, 1, 1)
        grid.addWidget(btn_rot_r, 1, 2)

        grid.addWidget(btn_bl, 2, 0)
        grid.addWidget(btn_rev, 2, 1)
        grid.addWidget(btn_br, 2, 2)

        teleop_layout.addLayout(grid)

        key_tip = QLabel("⌨️ 熱鍵: i(前) ,(後) j(左) l(右) u(左前) o(右前) m(左後) .(右後) k(停)")
        key_tip.setStyleSheet("font-size: 11px; color: #9BCEC1; margin-top: 2px;")
        teleop_layout.addWidget(key_tip)

        sidebar_layout.addWidget(self.teleop_box)


        # 1. Nav2 Real-Time Status Badge
        status_box = QGroupBox("Nav2 Real-Time Status (導航狀態)")
        status_box_layout = QVBoxLayout(status_box)

        self.lbl_nav_status = QLabel("⏳ [SEARCHING] 正在搜尋 /amcl_pose 機器人定位...")
        self.lbl_nav_status.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_nav_status.setStyleSheet("""
            font-size: 12px; font-weight: bold; padding: 6px; border-radius: 4px;
            background-color: #17354a; color: #00d2ff; border: 1px solid #17a2b8;
        """)
        status_box_layout.addWidget(self.lbl_nav_status)
        sidebar_layout.addWidget(status_box)

        # 2. DDS Domain & Fixed Frame Config
        conn_box = QGroupBox("Global Options & Mode")
        conn_layout = QVBoxLayout(conn_box)

        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel("運行模式:"))
        self.combo_app_mode = QComboBox()
        self.combo_app_mode.addItems([AppMode.NAVIGATION, AppMode.MAPPING])
        self.combo_app_mode.currentTextChanged.connect(self.on_app_mode_changed)
        mode_row.addWidget(self.combo_app_mode)
        conn_layout.addLayout(mode_row)

        frame_row = QHBoxLayout()
        frame_row.addWidget(QLabel("Fixed Frame:"))
        self.combo_fixed_frame = QComboBox()
        self.combo_fixed_frame.addItems(["map", "odom", "base_link", "laser_frame"])
        self.combo_fixed_frame.currentTextChanged.connect(self.on_fixed_frame_changed)
        frame_row.addWidget(self.combo_fixed_frame)
        conn_layout.addLayout(frame_row)

        domain_row = QHBoxLayout()
        domain_row.addWidget(QLabel("ROS_DOMAIN_ID:"))
        self.domain_spin = QSpinBox()
        self.domain_spin.setRange(0, 232)
        self.domain_spin.setValue(0)
        domain_row.addWidget(self.domain_spin)
        conn_layout.addLayout(domain_row)

        self.btn_toggle_dds = QPushButton("Stop Listener")
        self.btn_toggle_dds.clicked.connect(self.toggle_dds_listener)
        conn_layout.addWidget(self.btn_toggle_dds)

        self.btn_reset_cam = QPushButton("🎥 Fit Map View (重置全覽視角)")
        self.btn_reset_cam.setStyleSheet("background-color: #3a3f4d;")
        self.btn_reset_cam.clicked.connect(self.reset_view)
        conn_layout.addWidget(self.btn_reset_cam)

        sidebar_layout.addWidget(conn_box)

        # 3. Map & Costmap Layer Controls
        map_layers_box = QGroupBox("Map & Costmap Layers (地圖圖層)")
        map_layers_layout = QVBoxLayout(map_layers_box)

        self.chk_static_map = QCheckBox("🗺️ Static Map (/map)")
        self.chk_static_map.setChecked(True)
        self.chk_static_map.toggled.connect(self.on_static_map_toggled)
        map_layers_layout.addWidget(self.chk_static_map)

        self.chk_footprint = QCheckBox("📐 Footprint (/local_costmap/published_footprint)")
        self.chk_footprint.setChecked(True)
        self.chk_footprint.toggled.connect(self.on_footprint_toggled)
        map_layers_layout.addWidget(self.chk_footprint)

        self.chk_global_costmap = QCheckBox("🌐 Global Costmap (/global_costmap/costmap)")
        self.chk_global_costmap.setChecked(False)  # UNCHECKED BY DEFAULT!
        self.chk_global_costmap.toggled.connect(self.on_global_costmap_toggled)
        map_layers_layout.addWidget(self.chk_global_costmap)

        self.chk_local_costmap = QCheckBox("⚡ Local Costmap (/local_costmap/costmap)")
        self.chk_local_costmap.setChecked(True)
        self.chk_local_costmap.toggled.connect(self.on_local_costmap_toggled)
        map_layers_layout.addWidget(self.chk_local_costmap)

        self.chk_nav_path = QCheckBox("🟢 Nav2 Path (/plan, /path)")
        self.chk_nav_path.setChecked(True)
        self.chk_nav_path.toggled.connect(self.on_nav_path_toggled)
        map_layers_layout.addWidget(self.chk_nav_path)

        sidebar_layout.addWidget(map_layers_box)

        # 4. Nav2 & AMCL Tool Picker Box
        self.nav_tools_box = QGroupBox("Interactive 3D Tools")
        nav_tools_layout = QVBoxLayout(self.nav_tools_box)

        self.btn_mode_init_pose = QPushButton("📍 2D Pose Estimate (/initialpose)")
        self.btn_mode_init_pose.setCheckable(True)
        self.btn_mode_init_pose.setStyleSheet("background-color: #28a745; font-weight: bold;")
        self.btn_mode_init_pose.clicked.connect(lambda: self.set_interaction_mode(InteractionMode.INITIAL_POSE))
        nav_tools_layout.addWidget(self.btn_mode_init_pose)

        self.btn_mode_goal_pose = QPushButton("🎯 Nav2 Goal (/goal_pose)")
        self.btn_mode_goal_pose.setCheckable(True)
        self.btn_mode_goal_pose.setStyleSheet("background-color: #ff9500; font-weight: bold;")  # Orange as requested!
        self.btn_mode_goal_pose.clicked.connect(lambda: self.set_interaction_mode(InteractionMode.GOAL_POSE))
        nav_tools_layout.addWidget(self.btn_mode_goal_pose)

        self.btn_cancel_nav = QPushButton("🛑 Cancel Nav (終止導航)")
        self.btn_cancel_nav.setStyleSheet("background-color: #dc3545; font-weight: bold; padding: 6px;")
        self.btn_cancel_nav.setToolTip("即刻發送 Cancel Goal 請求終止機器人導航任務")
        self.btn_cancel_nav.clicked.connect(self.cancel_navigation_task)
        nav_tools_layout.addWidget(self.btn_cancel_nav)

        sidebar_layout.addWidget(self.nav_tools_box)

        # 5. Nav2 Multi-Point Waypoint Queue Box (Server Managed)
        self.wpt_box = QGroupBox("Nav2 Server Multi-Point (伺服器端巡航)")
        wpt_layout = QVBoxLayout(self.wpt_box)

        self.wpt_list_widget = QListWidget()
        self.wpt_list_widget.setMaximumHeight(125)
        wpt_layout.addWidget(self.wpt_list_widget)

        wpt_btn_row = QHBoxLayout()
        self.btn_mode_add_wpt = QPushButton("➕ Add Waypoint")
        self.btn_mode_add_wpt.setCheckable(True)
        self.btn_mode_add_wpt.setStyleSheet("background-color: #17a2b8; font-weight: bold; padding: 6px;")
        self.btn_mode_add_wpt.clicked.connect(lambda: self.set_interaction_mode(InteractionMode.ADD_WAYPOINT))

        self.btn_clear_wpt = QPushButton("🧹 Clear All Wpts")
        self.btn_clear_wpt.setStyleSheet("background-color: #4a4e5a; padding: 6px;")
        self.btn_clear_wpt.clicked.connect(self.clear_all_waypoints)

        wpt_btn_row.addWidget(self.btn_mode_add_wpt)
        wpt_btn_row.addWidget(self.btn_clear_wpt)
        wpt_layout.addLayout(wpt_btn_row)

        action_btn_row = QHBoxLayout()
        self.btn_start_wpt_following = QPushButton("🚩 Waypoint Following")
        self.btn_start_wpt_following.setStyleSheet("background-color: #8e44ad; font-size: 12px; font-weight: bold; padding: 8px;")  # Royal Violet
        self.btn_start_wpt_following.setToolTip("對應 RViz2 Start Waypoint Following (/follow_waypoints): 逐點停頓執行任務")
        self.btn_start_wpt_following.clicked.connect(self.start_waypoint_following)

        self.btn_start_through_poses = QPushButton("🚀 Nav Through Poses")
        self.btn_start_through_poses.setStyleSheet("background-color: #00b894; font-size: 12px; font-weight: bold; padding: 8px;")  # Emerald Teal
        self.btn_start_through_poses.setToolTip("對應 RViz2 Start Nav Through Poses (/navigate_through_poses): 平滑過點不留停留")
        self.btn_start_through_poses.clicked.connect(self.start_nav_through_poses)

        action_btn_row.addWidget(self.btn_start_wpt_following)
        action_btn_row.addWidget(self.btn_start_through_poses)
        wpt_layout.addLayout(action_btn_row)

        sidebar_layout.addWidget(self.wpt_box)


        splitter.addWidget(sidebar)

        # ================= CENTER 3D VIEWPORT =================
        self.viewport = Viewport3D()
        self.viewport.on_pose_selected_cb = self.on_3d_pose_selected
        splitter.addWidget(self.viewport)

        # ================= RIGHT EVENT LOG SIDEBAR =================
        right_sidebar = QWidget()
        right_layout = QVBoxLayout(right_sidebar)
        right_layout.setContentsMargins(10, 0, 0, 0)
        right_sidebar.setMinimumWidth(260)
        right_sidebar.setMaximumWidth(360)

        log_box = QGroupBox("System Event Log (系統與導航日誌)")
        log_box_layout = QVBoxLayout(log_box)

        self.log_widget = QListWidget()
        self.log_widget.setWordWrap(True)
        self.log_widget.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.log_widget.setStyleSheet("""
            QListWidget { background-color: #14161d; border: 1px solid #292d38; border-radius: 4px; }
            QListWidget::item { padding: 5px; border-bottom: 1px solid #222633; }
        """)
        log_box_layout.addWidget(self.log_widget)

        btn_clear_log = QPushButton("🧹 Clear Log")
        btn_clear_log.setStyleSheet("background-color: #3a3f4d; margin-top: 4px;")
        btn_clear_log.clicked.connect(self.log_widget.clear)
        log_box_layout.addWidget(btn_clear_log)

        right_layout.addWidget(log_box)
        splitter.addWidget(right_sidebar)

        splitter.setSizes([310, 740, 300])

        self.add_log_message("System initialized. Only Static Map displayed. Please click 2D Pose Estimate.")
        self.statusBar().showMessage("Ready. Select 2D Pose Estimate and draw arrow on map to localize.")

    def add_log_message(self, msg_text: str, color_hex: str = "#00d2ff"):
        now_str = datetime.now().strftime("%H:%M:%S")
        item_str = f"[{now_str}]  {msg_text}"
        item = QListWidgetItem(item_str)
        item.setForeground(QColor(color_hex))
        self.log_widget.addItem(item)
        self.log_widget.scrollToBottom()

    def _unlock_nav_ui(self):
        """Re-enable interaction tools and reset start button state."""
        self.btn_start_wpt_following.setText("🚩 Waypoint Following")
        self.btn_start_wpt_following.setEnabled(True)
        self.btn_start_through_poses.setText("🚀 Nav Through Poses")
        self.btn_start_through_poses.setEnabled(True)
        self.btn_mode_init_pose.setEnabled(True)
        self.btn_mode_goal_pose.setEnabled(True)
        self.btn_mode_add_wpt.setEnabled(True)
        self.set_interaction_mode(InteractionMode.NONE)

    def update_status_badge(self, status_code: int, status_str: str, source_topic: str = ""):
        """
        Display Nav2 navigation status in badge and log.
        Uses a dedup guard (self._last_status_code) to prevent repeated duplicate log messages.
        """
        if "/follow_waypoints" in source_topic:
            prefix = "🚩 [Waypoint Following]"
        elif "/navigate_through_poses" in source_topic:
            prefix = "🚀 [Nav Through Poses]"
        else:
            prefix = "🎯 [Nav2]"

        if status_code == self._last_status_code:
            return
        self._last_status_code = status_code

        if status_code == 4: # SUCCEEDED
            self.lbl_nav_status.setText(f"🎉 {prefix} 導航成功到達目的地！")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 13px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #213a34; color: #9BCEC1; border: 1px solid #9BCEC1;
            """)
            self.add_log_message(f"{prefix} 🎉 [SUCCEEDED] 多點巡航任務已全部成功完成！", "#9BCEC1")
            self._unlock_nav_ui()

        elif status_code == 5: # ABORTED
            self.lbl_nav_status.setText(f"⚠️ {prefix} 導航失敗 (障礙阻擋/超時)")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 13px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #3d1f1b; color: #FFB6A6; border: 1px solid #FFB6A6;
            """)
            self.add_log_message(f"{prefix} ⚠️ [ABORTED] 導航失敗！無法找到路徑或遭遇障礙物卡住！", "#FFB6A6")
            self._unlock_nav_ui()

        elif status_code == 2: # EXECUTING
            self.lbl_nav_status.setText("🔄 [EXECUTING] 導航執行中...")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 13px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #1e2c38; color: #67A2C5; border: 1px solid #67A2C5;
            """)
            self.add_log_message(f"{prefix} 🔄 Nav2 開始執行導航 (EXECUTING)...", "#67A2C5")

        elif status_code == 1: # ACCEPTED
            self.lbl_nav_status.setText("📍 [ACCEPTED] 目標點已接收")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 13px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #263832; color: #9BCEC1; border: 1px solid #9BCEC1;
            """)
            self.add_log_message(f"{prefix} 📍 Nav2 接收到巡航目標 (ACCEPTED)", "#9BCEC1")
            if hasattr(self, '_fw_timeout_timer'):
                self._fw_timeout_timer.stop()

        elif status_code == 6: # CANCELED
            self.lbl_nav_status.setText("🛑 [CANCELED] 導航已取消")
            self.lbl_nav_status.setStyleSheet("""
                font-size: 13px; font-weight: bold; padding: 6px; border-radius: 5px;
                background-color: #3d322a; color: #FFEBD3; border: 1px solid #FFB6A6;
            """)
            self.add_log_message(f"{prefix} 🛑 導航目標已取消 (CANCELED)", "#ffb030")
            if self._fw_task_running:
                self._fw_task_running = False
                self._unlock_nav_ui()

    def reset_view(self):
        self.viewport.reset_view()
        self.add_log_message("🎥 視角已自適應重置為靜態地圖全覽")
        self.statusBar().showMessage("View auto-fitted to Static Map dimensions.")

    def on_fixed_frame_changed(self, frame_name: str):
        self.viewport.fixed_frame = frame_name
        self.viewport.update()
        self.statusBar().showMessage(f"Fixed Frame changed to: [{frame_name}]")

    def on_static_map_toggled(self, checked: bool):
        self.viewport.show_static_map = checked
        self.viewport.update()

    def on_footprint_toggled(self, checked: bool):
        self.viewport.show_footprint = checked
        self.viewport.update()

    def on_global_costmap_toggled(self, checked: bool):
        self.viewport.show_global_costmap = checked
        self.viewport.update()

    def on_local_costmap_toggled(self, checked: bool):
        self.viewport.show_local_costmap = checked
        self.viewport.update()

    def on_nav_path_toggled(self, checked: bool):
        self.viewport.show_nav_path = checked
        self.viewport.update()

    def set_interaction_mode(self, mode: str):
        self.viewport.mode = mode
        self.btn_mode_init_pose.setChecked(mode == InteractionMode.INITIAL_POSE)
        self.btn_mode_goal_pose.setChecked(mode == InteractionMode.GOAL_POSE)
        self.btn_mode_add_wpt.setChecked(mode == InteractionMode.ADD_WAYPOINT)
        self.statusBar().showMessage(f"Active Mode: {mode}. Click and drag on ground canvas.")

    def on_3d_pose_selected(self, mode: str, x: float, y: float, yaw: float):
        frame_id = self.viewport.fixed_frame
        if mode == InteractionMode.INITIAL_POSE:
            self.dds_pub.publish_initial_pose(x, y, yaw, frame_id=frame_id)
            self._update_initial_localization_lock(True)
            self.viewport.update()

            self.add_log_message(f"📍 設定初始位置與姿態 ({frame_id}): ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)，已成功解鎖所有功能！", "#40ff70")
            self.statusBar().showMessage(f"Sent /initialpose ({frame_id}): ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)")
            self.set_interaction_mode(InteractionMode.NONE)

        elif mode == InteractionMode.GOAL_POSE:
            self.dds_pub.publish_goal_pose(x, y, yaw, frame_id=frame_id)
            self.add_log_message(f"🎯 發送 Nav2 Goal ({frame_id}): ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)", "#ff5560")
            self.statusBar().showMessage(f"Sent Nav2 Goal /goal_pose ({frame_id}): ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)")
            self.set_interaction_mode(InteractionMode.NONE)

        elif mode == InteractionMode.ADD_WAYPOINT:
            wpt = {"x": x, "y": y, "yaw": yaw}
            self.viewport.waypoints.append(wpt)
            self.update_waypoint_list_ui()
            self.viewport.update()
            self.add_log_message(f"➕ 新增巡航點 W{len(self.viewport.waypoints)}: ({x:.2f}, {y:.2f})", "#17a2b8")

    def update_waypoint_list_ui(self):
        self.wpt_list_widget.clear()
        for idx, wp in enumerate(self.viewport.waypoints):
            deg = math.degrees(wp["yaw"])
            item = QListWidgetItem(f"W{idx+1}: ({wp['x']:.2f}, {wp['y']:.2f})  Angle: {deg:.0f}°")
            item.setForeground(QColor(0, 210, 255))
            self.wpt_list_widget.addItem(item)

    def cancel_navigation_task(self):
        """Send Cancel Goal request to Nav2 Action Servers to abort active navigation."""
        self.dds_pub.cancel_all_navigation_goals()
        self._unlock_nav_ui()
        self.lbl_nav_status.setText("🛑 [CANCELED] 導航已手動中斷取消！")
        self.lbl_nav_status.setStyleSheet("""
            font-size: 14px; font-weight: bold; padding: 6px; border-radius: 4px;
            background-color: #383015; color: #ffb030; border: 1px solid #ff9500;
        """)
        self.add_log_message("🛑 已發送 Cancel Goal 請求，終止機器人所有導航任務！", "#ff5560")

    def clear_all_waypoints(self):
        self.viewport.waypoints.clear()
        self.update_waypoint_list_ui()
        self._fw_task_running = False
        self._nav_running = False
        self.current_wpt_index = -1
        self._unlock_nav_ui()
        self.viewport.update()
        self.add_log_message("🧹 清空所有巡航點", "#a0a8b8")

    def start_waypoint_following(self):
        """
        Send all waypoints to Nav2 /follow_waypoints Action Server (Server Managed).
        Identical to RViz2 'Start Waypoint Following'. Robot stops/executes task at each waypoint.
        """
        if len(self.viewport.waypoints) == 0:
            QMessageBox.warning(self, "No Waypoints", "Please add at least 1 Waypoint on the map first!")
            return

        n = len(self.viewport.waypoints)
        self._last_status_code = -1
        self.set_interaction_mode(InteractionMode.NONE)

        self.btn_start_wpt_following.setText(f"⏳ 巡航中 ({n}個點)")
        self.btn_start_wpt_following.setEnabled(False)
        self.btn_start_through_poses.setEnabled(False)
        self.btn_mode_init_pose.setEnabled(False)
        self.btn_mode_goal_pose.setEnabled(False)
        self.btn_mode_add_wpt.setEnabled(False)

        self.dds_pub.publish_follow_waypoints(
            self.viewport.waypoints,
            frame_id=self.viewport.fixed_frame
        )
        self.add_log_message(f"🚩 [Waypoint Following] 已發送 {n} 個點至 /follow_waypoints 伺服器", "#40ff70")

    def start_nav_through_poses(self):
        """
        Send all waypoints to Nav2 /navigate_through_poses Action Server (Server Managed).
        Identical to RViz2 'Start Nav Through Poses'. Robot smoothly passes through all waypoints without stopping.
        """
        if len(self.viewport.waypoints) == 0:
            QMessageBox.warning(self, "No Waypoints", "Please add at least 1 Waypoint on the map first!")
            return

        n = len(self.viewport.waypoints)
        self._last_status_code = -1
        self.set_interaction_mode(InteractionMode.NONE)

        self.btn_start_through_poses.setText(f"⏳ 平滑過點中 ({n}個點)")
        self.btn_start_wpt_following.setEnabled(False)
        self.btn_start_through_poses.setEnabled(False)
        self.btn_mode_init_pose.setEnabled(False)
        self.btn_mode_goal_pose.setEnabled(False)
        self.btn_mode_add_wpt.setEnabled(False)

        self.dds_pub.publish_nav_through_poses(
            self.viewport.waypoints,
            frame_id=self.viewport.fixed_frame
        )
        self.add_log_message(f"🚀 [Nav Through Poses] 已發送 {n} 個點至 /navigate_through_poses 伺服器", "#00d2ff")


    def toggle_dds_listener(self):
        if self.dds_thread and self.dds_thread.running:
            self.dds_thread.stop()
            self.dds_thread = None
            self.btn_toggle_dds.setText("Start Listener")
            self.btn_toggle_dds.setStyleSheet("background-color: #007acc;")
            self.add_log_message("🛑 已停止 DDS 監聽服務", "#ff5560")
        else:
            domain_id = self.domain_spin.value()
            self.dds_thread = DDSListenerThread(domain_id=domain_id, callback=self.on_dds_message_received)
            self.dds_thread.start()
            self.viewport.tf_tree = self.dds_thread.tf_tree
            self.btn_toggle_dds.setText("Stop Listener")
            self.btn_toggle_dds.setStyleSheet("background-color: #ff3b30;")
            self.add_log_message(f"▶ 啟動 DDS 監聽服務 (Domain {domain_id})", "#40ff70")

    def on_dds_message_received(self, topic_name: str, msg: dict):
        if topic_name == "/amcl_pose":
            if not self.amcl_pose_received:
                self.amcl_pose_received = True
                deg = math.degrees(msg.get("yaw", 0.0))
                self.add_log_message(
                    f"📍 [AMCL] 背景偵測到 AMCL 姿態: ({msg['x']:.2f}, {msg['y']:.2f}, {deg:.1f}°)。請點擊 2D Pose Estimate 確認初始位置以解鎖介面。",
                    "#a0a8b8"
                )

        elif topic_name in ("/navigate_to_pose/_action/status", "/follow_waypoints/_action/status"):
            code = msg.get("status_code", 0)
            status_str = msg.get("status_str", "UNKNOWN")
            self.update_status_badge(code, status_str, topic_name)

        elif topic_name == "/scan" and "points_3d" in msg:
            self.viewport.laser_points = msg["points_3d"]
            if "header" in msg and "frame_id" in msg["header"]:
                self.viewport.laser_frame_id = msg["header"]["frame_id"]
            self.viewport.update()

        elif topic_name in ("/local_costmap/published_footprint", "/global_costmap/published_footprint", "/local_costmap/footprint", "/global_costmap/footprint", "/footprint") and "points_3d" in msg:
            self.viewport.footprint_points = msg["points_3d"]
            if "header" in msg and "frame_id" in msg["header"]:
                self.viewport.footprint_frame_id = msg["header"]["frame_id"]
            self.viewport.update()

        elif topic_name in ("/plan", "/path", "/received_global_plan") and "points_3d" in msg:
            self.viewport.nav_path_points = msg["points_3d"]
            if "header" in msg and "frame_id" in msg["header"]:
                self.viewport.nav_path_frame_id = msg["header"]["frame_id"]
            self.viewport.update()

        elif topic_name == "/map":
            is_first_map = (self.viewport.static_map_msg is None)
            self.viewport.static_map_msg = msg
            self.viewport.static_map_pixmap = occupancy_grid_to_qpixmap(msg["data"], layer_type="STATIC")
            
            # Auto-fit initial perspective to match Static Map dimensions
            if not self.map_auto_fitted or is_first_map:
                self.viewport.auto_fit_static_map()
                self.map_auto_fitted = True
                gh, gw = msg["data"].shape
                self.add_log_message(f"🗺️ [地圖] 成功載入 /map 地圖 ({gw}x{gh} 像素, 解析度 {msg['resolution']}m/px)", "#00d2ff")

            self.viewport.update()

        elif topic_name == "/map_updates":
            if self.viewport.static_map_msg and "data" in self.viewport.static_map_msg:
                try:
                    ux, uy = msg["x"], msg["y"]
                    uw, uh = msg["width"], msg["height"]
                    u_data = msg["data"]
                    if len(u_data) == uw * uh:
                        patch_2d = u_data.reshape((uh, uw))
                        gh, gw = self.viewport.static_map_msg["data"].shape
                        if uy + uh <= gh and ux + uw <= gw:
                            self.viewport.static_map_msg["data"][uy:uy+uh, ux:ux+uw] = patch_2d
                            self.viewport.static_map_pixmap = occupancy_grid_to_qpixmap(self.viewport.static_map_msg["data"], layer_type="STATIC")
                            self.viewport.update()
                except Exception:
                    pass

        elif topic_name in ("/global_costmap/costmap", "/global_costmap/costmap_raw"):
            self.viewport.global_costmap_msg = msg
            self.viewport.global_costmap_pixmap = occupancy_grid_to_qpixmap(msg["data"], layer_type="GLOBAL_COSTMAP")
            self.viewport.update()

        elif topic_name in ("/local_costmap/costmap", "/local_costmap/costmap_raw"):
            self.viewport.local_costmap_msg = msg
            self.viewport.local_costmap_pixmap = occupancy_grid_to_qpixmap(msg["data"], layer_type="LOCAL_COSTMAP")
            self.viewport.update()

    def setup_timer(self):
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_ui_state)
        self.timer.start(200)

    def update_ui_state(self):
        if not self.dds_thread or not self.dds_thread.running:
            return

        known = self.dds_thread.tf_tree.get_known_frames()
        current_count = self.combo_fixed_frame.count()
        if len(known) != current_count:
            curr_txt = self.combo_fixed_frame.currentText()
            self.combo_fixed_frame.blockSignals(True)
            self.combo_fixed_frame.clear()
            self.combo_fixed_frame.addItems(known)
            idx = self.combo_fixed_frame.findText(curr_txt)
            if idx >= 0:
                self.combo_fixed_frame.setCurrentIndex(idx)
            self.combo_fixed_frame.blockSignals(False)


def auto_check_and_setup_firewall():
    """
    Automatically check and register Windows Firewall rules for ROS 2 DDS UDP ports (7400-7600).
    Runs silently if rules already exist. Handles UTF-8 / CP950 encoding gracefully using raw bytes.
    """
    if os.name != 'nt':
        return
    try:
        cmd_check = 'netsh advfirewall firewall show rule name="ROS2_DDS_Viewer"'
        res = subprocess.run(cmd_check, capture_output=True, shell=True)
        if res.stdout and b"ROS2_DDS_Viewer" in res.stdout:
            return  # Rule already configured, skip!

        # Rule missing, request elevation to add firewall rule
        rule_cmd = (
            'netsh advfirewall firewall add rule name="ROS2_DDS_Viewer" dir=in action=allow protocol=UDP localport=7400-7600 & '
            'netsh advfirewall firewall add rule name="ROS2_DDS_Viewer_Out" dir=out action=allow protocol=UDP localport=7400-7600'
        )
        ctypes.windll.shell32.ShellExecuteW(None, "runas", "cmd.exe", f"/c {rule_cmd}", None, 0)
    except Exception as e:
        print(f"[Firewall Auto-Setup Note] {e}")

def main():
    auto_check_and_setup_firewall()
    app = QApplication(sys.argv)

    dlg = ModeSelectionDialog()
    if dlg.exec() != QDialog.DialogCode.Accepted:
        sys.exit(0)

    win = MainWindow(initial_mode=dlg.selected_mode)
    win.show()
    win.activateWindow()
    win.setFocus()
    QTimer.singleShot(100, lambda: (win.activateWindow(), win.setFocus()))
    sys.exit(app.exec())

if __name__ == "__main__":
    main()

