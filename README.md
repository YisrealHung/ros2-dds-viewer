# reRViz2 — ROS 2 DDS Viewer (Frontend/Backend Edition)

> 前後端分離架構重構版，通訊更穩定，效能更高，視覺更現代

---

## 快速啟動

```bash
# 方法 1: 直接雙擊
start.bat

# 方法 2: 命令列
cd backend
python main.py

# 方法 3: 指定選項
python backend/main.py --domain 0 --ws-port 9090 --http-port 8080
```

程式啟動後會自動開啟瀏覽器至 `http://127.0.0.1:8080/`

---

## 依賴套件

```bash
pip install cyclonedds websockets pillow
```

- `cyclonedds` — ROS 2 DDS 通訊引擎（必須）
- `websockets`  — WebSocket 後端伺服器（必須）
- `pillow`      — PNG 圖片編碼，地圖傳輸（建議）

---

## 架構說明

```
reRViz2/
├── backend/          # Python 後端
│   ├── main.py       # 主入口，啟動所有服務
│   ├── dds_engine.py # CycloneDDS 監聽引擎
│   ├── dds_publisher.py # DDS 發佈（Nav2 命令）
│   ├── ws_server.py  # WebSocket 服務器
│   ├── tf_tree.py    # TF 座標樹
│   └── dds_config.xml # DDS 網路設定
│
├── frontend/         # Web 前端
│   ├── index.html    # 主頁面
│   ├── css/style.css # Cinema Dark 設計系統
│   └── js/
│       ├── renderer.js  # Canvas 2D 地圖渲染器
│       ├── controls.js  # 控制面板邏輯
│       └── app.js       # WebSocket + 訊息路由
│
└── start.bat         # Windows 一鍵啟動
```

---

## 功能列表

| 功能 | Topic / Action | 支援 |
|------|---------------|------|
| Static Map | `/map` | ✅ |
| SLAM 動態地圖更新 | `/map_updates` | ✅ |
| LiDAR 點雲 | `/scan` | ✅ |
| Robot Footprint | `/local_costmap/published_footprint` | ✅ |
| Global Costmap | `/global_costmap/costmap` | ✅ |
| Local Costmap | `/local_costmap/costmap` | ✅ |
| Nav2 Path | `/plan`, `/path`, `/received_global_plan` | ✅ |
| 2D Pose Estimate | `/initialpose` | ✅ |
| Nav2 Goal | `/goal_pose` + `/navigate_to_pose` | ✅ |
| Waypoint Following | `/follow_waypoints` | ✅ |
| Nav Through Poses | `/navigate_through_poses` | ✅ |
| Cancel Navigation | Action Cancel Goal | ✅ |
| Teleop /cmd_vel | `/cmd_vel`, `/cmd_vel_teleop` | ✅ |
| TF Tree | `/tf`, `/tf_static` | ✅ |
| AMCL Pose | `/amcl_pose` | ✅ |

---

## DDS 設定 (`backend/dds_config.xml`)

編輯此檔案設定網路介面：

```xml
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <!-- 設定您的網路介面 IP -->
      <NetworkInterfaceAddress>192.168.50.218</NetworkInterfaceAddress>
      <AllowMulticast>true</AllowMulticast>
    </General>
    <Discovery>
      <Peers>
        <Peer Address="192.168.50.1"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
```

---

## 原版對比

| 特性 | 原版 (PyQt6) | reRViz2 (前後端) |
|------|-------------|-----------------|
| 通訊穩定性 | ⚠️ 跨執行緒 UI 呼叫 | ✅ asyncio Queue + WS |
| UI 渲染 | PyQt6 paintEvent | ✅ Canvas 2D RAF |
| 依賴 | PyQt6 (GPL) | ✅ 僅 Python 標準庫 + 小套件 |
| 遠端存取 | ❌ 僅本機 | ✅ 任何設備的瀏覽器 |
| 設計 | 基本 Qt 樣式 | ✅ Cinema Dark Glassmorphism |

---

*reRViz2 — Refactored with Frontend/Backend Architecture*
