# ros2-dds-viewer

> 一個輕量級、免安裝 ROS 2 的 Windows 獨立瀏覽器，專為 ROS 2 導航 (Nav2) 與建圖 (SLAM) 設計。

基於 CycloneDDS 開發的 `ros2-dds-viewer` 允許您在**完全沒有安裝 ROS 2** 的 Windows 電腦上，直接透過瀏覽器監控與控制您的 ROS 2 機器人。

---

## 🌟 主要特色

- **完全獨立運作**：打包成單一 `.exe` 執行檔，免除複雜的 Python 與 ROS 2 環境設定。
- **動態網路選擇**：內建智慧型啟動介面，直接在網頁上下拉選擇您的網卡 (IP) 與目標機器人，不再需要手動編輯設定檔！
- **雙模式架構**：
  - **Nav2 導航模式**：支援 2D Pose 初始定位鎖定、單點目標 (Goal Pose) 與多點巡航 (Waypoint Follower)。
  - **SLAM 建圖模式**：無需初始定位，即時繪製動態地圖、雷達點雲，並支援鍵盤方向鍵直接控制機器人移動 (`/cmd_vel`)。
- **現代化介面**：使用純 HTML5 Canvas 渲染，流暢且不吃資源的深色 Cinema UI。

---

## ⚠️ 系統需求與前置作業

這支程式運行在 Windows 系統上，底層依賴於網路封包攔截技術來實現高效的 DDS 通訊。因此您**必須安裝 Npcap**：

1. 請至 Npcap 官方網站下載：[https://npcap.com/#download](https://npcap.com/#download)
2. 執行安裝程式，**安裝過程請保持預設選項即可**。
3. 若您的防火牆跳出警告，請務必允許 `ros2-dds-viewer.exe` 存取私人/公用網路。

---

## 🚀 快速啟動

1. 直接雙擊資料夾內的 **`ros2-dds-viewer.exe`**。
2. 程式將開啟一個黑色的背景終端機視窗，並**自動在您的瀏覽器中打開操作網頁**。
3. 在網頁的「系統啟動設定」對話框中：
   - 選擇您的**本機網路介面** (如果您同時連著 Wi-Fi 與機器人的區域網路，請務必手動選擇對應的 IP)。
   - 確認**目標機器人 IP** (預設為 `192.168.50.1`)。
4. 點選 **「Nav2 導航模式」** 或 **「SLAM 建圖模式」**，系統即會自動產生 DDS 設定並連線至機器人！
5. 不使用時，您可以直接關閉黑色的終端機視窗來結束程式。

---

## 📡 支援的 ROS 2 主題與動作

| 種類 | Topic / Action Name | 支援 |
|------|--------------------|------|
| Static Map | `/map` | ✅ |
| SLAM Updates | `/map_updates` | ✅ |
| LiDAR Scan | `/scan` | ✅ |
| Robot Footprint | `/local_costmap/published_footprint` | ✅ |
| Global Costmap | `/global_costmap/costmap` | ✅ |
| Local Costmap | `/local_costmap/costmap` | ✅ |
| Path / Plan | `/plan`, `/path`, `/received_global_plan` | ✅ |
| Initial Pose | `/initialpose` | ✅ |
| Nav2 Goal | `/goal_pose` + `/navigate_to_pose` (Action) | ✅ |
| Waypoint Follow | `/follow_waypoints` (Action) | ✅ |
| Teleop | `/cmd_vel` | ✅ |
| TF Tree | `/tf`, `/tf_static` | ✅ |
| AMCL Pose | `/amcl_pose` | ✅ |

---

## 💻 開發者與架構說明

本專案採用前後端分離架構，並透過 PyInstaller 打包為獨立執行檔：

- **Backend (Python)**：使用 `cyclonedds-python` 直接解析 RTPS 封包，維持完整的 TF Tree 並監聽所有 Topic，再透過 `websockets` 將資料轉發給前端。
- **Frontend (Web)**：使用 Vanilla JS 與 Canvas 2D API 進行高速渲染，無需任何前端框架。

如果您希望自行修改源碼並重新編譯：
```bash
cd backend
# 安裝依賴
pip install cyclonedds websockets pillow
# 重新打包
python -m PyInstaller --noconfirm --onefile --console --add-data "..\frontend;frontend" --collect-all cyclonedds --name "ros2-dds-viewer" main.py
```
