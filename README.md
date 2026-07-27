# ROS 2 DDS 3D Viewer & Nav2 Multi-Point Controller 🤖

![License: GPLv3](https://img.shields.io/badge/License-GPLv3-blue.svg)
![Python](https://img.shields.io/badge/Python-3.10%2B-brightgreen.svg)
![Platform](https://img.shields.io/badge/Platform-Windows%20Native-0078D6.svg)
![DDS](https://img.shields.io/badge/DDS-Eclipse%20CycloneDDS-orange.svg)
![UI](https://img.shields.io/badge/UI-PyQt6%20Soft%20Pastel-ffb6a6.svg)

全 Windows 原生免安裝 ROS 2 (Standalone Python CycloneDDS) 之高顏值 3D 地圖視覺化與 Nav2 多點導航控制系統。

---

## ✨ 核心特色 (Key Features)

- 🎨 **莫蘭迪馬卡龍 (Soft Pastel) 典雅 UI**：
  採用 4 大典雅柔和色票（Peach `#FFB6A6` / Beige `#FFEBD3` / Teal `#9BCEC1` / Soft Blue `#67A2C5`），擺脫傳統工程介面的沉悶質感。
- ⚡ **開機「秒產生、零延遲」瞬間加載**：
  - 精確對齊 Nav2 官方廣播 Topic `/local_costmap/published_footprint`，徹底解決 DDS 死鎖空等待。
  - 無阻塞 QoS 策略（10ms Max Blocking），地圖與點雲在 10 毫秒內瞬間完成匹配解包。
- 🎛️ **RViz2 對標雙 Action 導航控制**：
  - **`🚩 Waypoint Following` (`/follow_waypoints`)**：對應 RViz2 *Start Waypoint Following*，抵達每點停頓執行關聯任務。
  - **`🚀 Nav Through Poses` (`/navigate_through_poses`)**：對應 RViz2 *Start Nav Through Poses*，連續平滑通過各 Waypoint 不停頓。
  - **`🎯 Nav2 Goal` (`/goal_pose` & `/navigate_to_pose`)**：單點目標姿態下達與即時取消。
- 🛡️ **開路自動檢查與開通 Windows 防火牆**：
  軟體啟動時自動靜默檢查並開通 DDS UDP Port (`7400-7600`)，無須手動設定防火牆。
- 📦 **免安裝綠色軟體 (Standalone Executable)**：
  直接下載雙擊 `dist\ROS2_DDS_Viewer\ROS2_DDS_Viewer.exe` 即可開箱即用，無需安裝 Python、ROS 2 或任何開發環境。
- 🌐 **跨 DDS 廠商 100% 通用**：
  採用外置通用配置文件 `dds_config.xml`，不論實體機器人端使用的是 **FastDDS** 還是 **CycloneDDS**，皆能無縫雙向連線！

---

## 🚀 使用方法 (Usage Guide)

### 1. 直接下載雙擊執行 (免安裝環境)

1. 下載本專案中的 `dist\ROS2_DDS_Viewer\` 資料夾。
2. 雙擊裡面的 **`ROS2_DDS_Viewer.exe`** 即可直接運行軟體！
3. （可選）同級目錄下的 `dds_config.xml` 為通用配置文件，如遇特殊多網卡環境可以記事本打開編輯 IP。

---

### 2. 開發者原始碼執行 (Source Code Development)

若您欲二次開發或直接執行 Python 原始碼：

1. **安裝依賴套件**：
   ```bash
   pip install PyQt6 cyclonedds numpy
   ```
2. **啟動軟體**：
   雙擊執行 `start_viewer.bat` 或在 Terminal 執行：
   ```bash
   python main_gui.py
   ```

---

## ⚙️ 系統網路與 Topic 規格 (ROS 2 Specs)

| 功能話題 (Topic / Action) | ROS 2 訊息類型 (Message Type) | 預設 QoS Profile |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | BestEffort + Volatile |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Reliable + TransientLocal |
| `/local_costmap/published_footprint` | `geometry_msgs/msg/PolygonStamped` | BestEffort + Volatile |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Reliable + Volatile |
| `/follow_waypoints` | `nav2_msgs/action/FollowWaypoints` | Reliable + Volatile |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | Reliable + Volatile |

---

## 📜 授權條款與合規聲明 (License & Open Source Compliance)

本專案採用 **[GNU General Public License v3.0 (GPLv3)](LICENSE)** 自由開源授權協議。

### 開源說明：
本專案使用了 **PyQt6** 作為圖形介面框架。由於 PyQt6 採用 **GPLv3 授權**，依據 GNU GPLv3 條款要求，本專案完整原始碼以 **GPLv3** 免費開源提供給社群使用與改進。

您可以自由下載、修改與再發布本專案，唯再發布之衍生作品亦須依據 GPLv3 條款保持開源。

---

*Developed with ❤️ by **Gemini 3.6 Flash** for ROS 2 Robotics Community.*

