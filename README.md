# ROS 2 DDS Viewer & Nav2 Controller（Rust 版）

![License: GPLv3](https://img.shields.io/badge/License-GPLv3-blue.svg)
![Rust](https://img.shields.io/badge/Rust-2024-orange.svg)
![Platform](https://img.shields.io/badge/Platform-Windows-0078D6.svg)
![UI](https://img.shields.io/badge/UI-egui-blue.svg)

在 Windows 上直接看 ROS 2 機器人的地圖、雷射、costmap、路徑，並下達 Nav2 導航和遙控指令。
**不需要安裝 ROS 2、Python 或任何 runtime**：一個約 16 MB 的 exe 就能用。

這個分支用 Rust 重寫（DDS 用純 Rust 的 [RustDDS](https://github.com/Atostek/RustDDS) / [ros2-client](https://github.com/Atostek/ros2-client)，介面用 [egui](https://github.com/emilk/egui)）。
舊的 PyQt6 版在 `main` 分支，瀏覽器版在 `v2.0` 分支。

---

## 使用方法

1. 編譯（或拿別人編好的 `ros2-dds-viewer.exe`）：
   ```powershell
   cargo build --release
   ```
   產物在 `target\release\ros2-dds-viewer.exe`。
2. 執行後在左側選：
   - **本機網卡**：和機器人同網段的那張（預設「自動」會用所有可用網卡）
   - **ROS_DOMAIN_ID**：和機器人一樣
   - **機器人 RMW**：機器人用 Fast DDS（Humble/Jazzy 預設）還是 Cyclone DDS
   - **Nav2 版本**：Humble，或 Iron / Jazzy（兩者的 FollowWaypoints goal 格式不同）
   - **/cmd_vel 型別**：Twist 或 TwistStamped（Jazzy 的部分設定用 Stamped）
3. 按「連線」。第一次使用若收不到資料，按「允許此程式通過防火牆」（會跳出 UAC）。

### 模式

- **Nav2 導航**：先用「2D Pose Estimate」在地圖上按住拖曳設定初始位置，之後才會顯示 costmap/路徑並解鎖導航工具：
  - Nav2 Goal（`/navigate_to_pose`）
  - 巡航點 → Waypoint Following（`/follow_waypoints`）或 Nav Through Poses（`/navigate_through_poses`）
  - 取消導航（Cancel All）
- **SLAM 建圖**：顯示即時地圖，啟用遙控：
  - 方向鍵（可同時按，例如前進＋左轉）或按住畫面按鈕
  - **放開就停**，空白鍵緊急煞車，視窗失去焦點會自動煞車
  - 指令以 10 Hz 重送；如果介面卡住超過 0.4 秒，DDS 執行緒會自己送 0 讓機器人停下

### 地圖操作

滾輪縮放（以游標為中心）、右鍵或中鍵拖曳平移、Shift + 左鍵拖曳旋轉、F 重置為地圖全覽。
Fixed Frame 可在左下角切換；找不到 TF 的圖層會在畫面上顯示警告，而不是畫在錯的位置。

---

## 訂閱與發布

| Topic / Action | 型別 | 說明 |
| :--- | :--- | :--- |
| `/map`、`/map_updates` | `nav_msgs/OccupancyGrid`、`map_msgs/OccupancyGridUpdate` | latched 與 best-effort 都會收 |
| `/global_costmap/costmap`、`/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | |
| `/scan` | `sensor_msgs/LaserScan` | |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | 完整 TF 樹，可往上、往下、跨分支查詢 |
| `/local_costmap/published_footprint`、`/global_costmap/published_footprint` | `geometry_msgs/PolygonStamped` | |
| `/plan`、`/received_global_plan`、`/path` | `nav_msgs/Path` | |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 發布，固定在 `map` frame |
| `/cmd_vel` | `geometry_msgs/Twist` 或 `TwistStamped` | 發布，只發這一個 topic |
| `/navigate_to_pose`、`/follow_waypoints`、`/navigate_through_poses` | `nav2_msgs/action/*` | 真正的 ROS 2 action client |

---

## 相對舊版修掉的問題

- DDS 執行緒不再直接碰 UI（改用 channel），不會因跨執行緒操作而當掉
- Action 用正確的 RMW request header 和 goal id；只看「自己送出的那個 goal」的狀態：
  - Waypoint Following 不會在第一個點完成時就被誤判成全部完成
  - 狀態碼 5 = Canceled、6 = Aborted（舊版兩個寫反）
- Goal 只送 action，不再同時發 `/goal_pose` 造成重複導航
- `/cmd_vel` 只寫一個 topic（舊版寫 6 份，含 `/cmd_vel_nav`），並加上 deadman 自動煞車
- 地圖改用 GPU 貼圖一次畫完（舊版重複畫 16 次，透明度疊加變色）
- 不用 2 ms 輪詢；`/map` 不再用三種 QoS 訂閱三次；不再把 `costmap_raw` 當 OccupancyGrid 解析
- Domain ID 可以設定（舊版 publisher 寫死 0）
- 防火牆改用「程式規則」，任何 Domain 的 port 都涵蓋（舊版只開 7400–7600）
- 自動略過 Windows 上斷線網卡的 169.254.x.x 位址（否則 DDS 起不來）
- 不再把編好的 exe 和 `dist/` commit 進 repo

---

## 已知限制（請先讀）

- **還沒有接實體機器人驗證。** 已測過：本機模擬機器人，以及 WSL 裡真正的 ROS 2 Humble（Fast DDS 和 Cyclone DDS 都測過，跨主機）上的假 Nav2 action server。
- **沒有 unicast peer 設定**：RustDDS 只支援 multicast 探索。如果機器人網路擋 multicast（某些 Wi-Fi AP、VPN），會連不上；舊版 CycloneDDS 的固定 Peer IP 功能目前無法提供。
- **「機器人 RMW」必須選對**：RMW 選錯時，地圖、TF、遙控照常運作，但 Nav2 action 不會有回應，畫面會在 5 秒後提示檢查這個設定。
- **Humble 機器人上 `ros2 node list` 看不到 viewer**：ros2-client 在編譯時決定 ROS 圖譜資訊的格式，目前用 Iron 以後的格式，Humble 的 RMW 解析不了，機器人端 log 會出現 `sequence size exceeds remaining buffer`（Fast DDS）或 `invalid data size`（Cyclone）。只影響節點列表，不影響 topic、action 和遙控。
- **Nav2 版本**：支援 Humble 和 Iron/Jazzy 的 goal 格式；Kilted 以後未驗證。
- 沒有 3D 顯示（只有 2D 俯視圖）。

---

## 開發

```powershell
cargo test
```

包含單元測試和端對端測試：`tests/loopback.rs` 透過真正的 DDS（本機）連到 `tests/common/mock.rs` 的模擬機器人，驗證地圖、TF、三種 action、取消、deadman、initial pose。

接上機器人（或 WSL 裡的 ROS 2）時，可以用 probe 檢查 topic、action、取消和遙控是否都通。對方需要發布 `std_msgs/String` 的 `/probe_heartbeat`（用來分辨「網路不通」和「action 不通」）：

```powershell
cargo run --example probe_nav2 -- <domain_id> <fastdds|cyclone> [humble|jazzy] [網卡IP]
```

想不接機器人試用介面：

```powershell
cargo run --example mock_robot -- 7
```

```powershell
$env:ROS2_VIEWER_AUTOCONNECT = "7"; cargo run
```

（`ROS2_VIEWER_AUTOCONNECT` 是開發用捷徑：啟動時自動用該 Domain 連線；加 `$env:ROS2_VIEWER_MODE = "mapping"` 進入建圖模式。）

---

## 授權

[GNU General Public License v3.0](LICENSE)。
