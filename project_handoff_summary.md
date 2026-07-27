# ROS 2 DDS Viewer & Nav2 Controller (Standalone Windows) - AI Handoff & Project Summary

> **專案簡介**：本專案為一套運行於原生 Windows (10/11) 環境下、**無需安裝任何 ROS 2、Linux 或 WSL** 的獨立 ROS 2 DDS 3D 視角控制台與 Nav2 導航控制器。
> **主要用途**：透過局域網 (LAN) 原生 DDS RTPS 通訊協定，即時接收實體機器人的光達、靜態地圖、代價地圖 (Costmap)、Footprint 與 TF 座標系，並具備 2D Pose 定位與 Nav2 導航目標發射功能。

---

## 📁 清理後的核心程式碼架構 (Core Cleaned Directory Map)

| 檔案名稱 | 語言 / 類型 | 核心功能說明 |
| :--- | :--- | :--- |
| **[`main_gui.py`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/main_gui.py)** | Python (PyQt6) | 主 UI 介面、左側邊欄控制面板、3D 視角繪製引擎 (`Viewport3D`)、圖層堆疊與 Nav2 巡航隊列。 |
| **[`dds_client.py`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/dds_client.py)** | Python (CycloneDDS) | DDS RTPS 監聽引擎線程，接收 `/scan`, `/map`, Costmaps, Footprints, Paths, Action Status 與 `/tf`。 |
| **[`dds_publisher.py`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/dds_publisher.py)** | Python (CycloneDDS) | DDS RTPS 發送引擎，負責發射 `/initialpose`, `/goal_pose` 及 Nav2 Action 命令。 |
| **[`tf_tree.py`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/tf_tree.py)** | Python | 線程安全的 4x4 齊次變換矩陣 TF 樹 (`TFTree`)，計算 `map` $\to$ `odom` $\to$ `base_link` $\to$ `laser_frame`。 |
| **[`cyclonedds.xml`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/cyclonedds.xml)** | XML 設定檔 | Eclipse CycloneDDS 多播與網卡設定檔 (`AllowMulticast=true`)。 |
| **[`start_viewer.bat`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/start_viewer.bat)** | Windows Bat 檔 | 雙擊直接啟動主控制台 (`main_gui.py`) 的開機腳本。 |
| **[`mock_publisher.py`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/mock_publisher.py)** | Python (模擬器) | 當無實體機器人連線時，用於測試控制台功能之模擬 ROS 2 機器人發送器。 |
| **[`run_mock_robot.bat`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/run_mock_robot.bat)** | Windows Bat 檔 | 雙擊啟動模擬機器人的測試腳本。 |
| **[`setup_firewall.bat`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/setup_firewall.bat)** | Windows PowerShell | Windows 防火牆 UDP 多播 Port 解鎖腳本。 |

---

## 🎨 已完成之功能清單 (Completed Features Status)

1. ✅ **機器人座標軸長度**：`base_link` 機器人中心座標軸縮短為原先 0.5 倍（長度 0.4m）。
2. ✅ **綠色 Nav2 規劃路徑**：即時繪製 `/plan`、`/path`、`/received_global_plan`（綠色亮眼路徑）。
3. ✅ **半透明膨脹漸層代價地圖 (Costmaps)**：
   - 局部地圖 (`/local_costmap/costmap`)：溫柔柔和的玫瑰紅半透明膨脹區 (透明度 $\sim 10\% \dots 43\%$)。
   - 全局地圖 (`/global_costmap/costmap`)：比局部地圖再淡 10% (透明度 $\sim 6\% \dots 33\%$)。
4. ✅ **正上方初始視角與自適應縮放**：
   - 預設啟動視角為俯視正上方（Pitch 89.0°, Yaw 0.0°）。
   - 視角中心與縮放距離會自動依據靜態地圖 (`/map`) 的實際物理尺寸自適應居中與縮放。
5. ✅ **Nav2 實體導航狀態與日誌欄**：
   - 左側側邊欄具備彩色狀態徽章與滾動日誌欄 (`QListWidget`)，即時解析 `/navigate_to_pose/_action/status` (ACCEPTED, EXECUTING, SUCCEEDED, ABORTED, CANCELED)。
6. ✅ **黃色光達點雲 (LiDAR)**：
   - `/scan` 光達點雲統一呈現亮黃色，並與機器人座標動態同步。
7. ✅ **定位前嚴格隱藏無效圖層**：
   - 在尚未進行 `2D Pose Estimate` 初始定位前，**僅顯示靜態地圖 (`/map`)**。
   - 光達、代價地圖、機器人座標軸與 Path 一律隱藏，直到完成 2D 定位。
8. ✅ **UI 專有名詞優化**：
   - 移除所有 Camera 字眼，按鈕統一更名為 `🎥 Fit Map View (重置全覽視角)`。
9. ✅ **機器人 Footprint 輪廓**：
   - 即時繪製 `/local_costmap/footprint` 多邊形，青色外框搭配半透明填充。
10. ✅ **全局地圖預設取消勾選**：
    - `self.chk_global_costmap.setChecked(False)` 預設啟動時不勾選，提供更清爽的視角。

---

## ⚙️ 核心技術規格與 QoS Profile 對照

### 1. Topics 與 QoS 規格
- `/scan`: `BestEffort` + `Volatile` (`LaserScan`)
- `/map`: `Reliable` + `TransientLocal` (`OccupancyGrid` - 鎖存話題，讓後加入者即刻收到地圖)
- `/global_costmap/costmap`: `Reliable` + `TransientLocal`
- `/local_costmap/costmap`: `BestEffort` + `Volatile`
- `/local_costmap/footprint`: `BestEffort` + `Volatile` (`PolygonStamped`)
- `/plan`, `/path`: `BestEffort` + `Volatile` (`Path`)
- `/tf`: `Reliable` + `Volatile` (`TFMessage`)
- `/tf_static`: `Reliable` + `TransientLocal` (`TFMessage`)
- `/initialpose`: `Reliable` + `Volatile` (`PoseWithCovarianceStamped`)
- `/goal_pose`: `Reliable` + `Volatile` (`PoseStamped`)
- `/navigate_to_pose/_action/send_goal`: `Reliable` + `Volatile` (`SendGoalRequest`)

### 2. 視角圖層堆疊順序 (Strict Layer Stacking - Bottom to Top)
1. 網格地面 (Ground Grid)
2. 靜態地圖 (Static Map - `/map`)
3. 全局代價地圖 (Global Costmap)
4. 局部代價地圖 (Local Costmap)
5. Nav2 規劃路徑 (Nav2 Path - `/plan`)
6. 光達點雲 (LiDAR Scan Points - 黃色)
7. 機器人 Footprint 多邊形 (`/local_costmap/footprint`)
8. 機器人中心座標軸 (`base_link` - 0.4m)
9. 互動元件 (Waypoints 巡航點 & 2D Pose 拖曳指標)

---

## 🚀 給接手開發的模型/開發者的說明 (Handoff Instructions)

1. **啟動方式**：
   直接雙擊 [`start_viewer.bat`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/start_viewer.bat) 即可啟動 UI 視窗。
2. **無實體機器人時的測試**：
   可雙擊 [`run_mock_robot.bat`](file:///c:/Users/icshop.edu4/Desktop/ros2_shower/run_mock_robot.bat) 啟動虛擬機器人測試。
3. **擴充建議**：
   - 目前專案已完全回復至穩定的 Checkpoint 5 狀態。
   - 若未來需擴充 Nav2 多點巡航 (Multi-Point Navigation)，請注意 ROS 2 Action IDL 中 `unique_identifier_msgs/UUID` 必須為 `array[uint8, 16]` 固定長度陣列，避免 CDR deserialization 錯誤。
