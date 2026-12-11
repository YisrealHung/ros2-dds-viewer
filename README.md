# ROS 2 DDS Viewer & Nav2 Controller

![License: GPLv3](https://img.shields.io/badge/License-GPLv3-blue.svg)
![Rust](https://img.shields.io/badge/Rust-2024-orange.svg)
![Platform](https://img.shields.io/badge/Platform-Windows%2010%2F11-0078D6.svg)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Iron%20%7C%20Jazzy-22314E.svg)

在 Windows 上直接看 ROS 2 機器人的地圖、雷射、costmap、規劃路徑，並對 Nav2 下達導航指令、用鍵盤遙控機器人。

**不需要安裝 ROS 2、Python、WSL 或任何 runtime。** 一個約 16 MB 的 `ros2-dds-viewer.exe`，複製到任何 Windows 10/11 電腦都能直接執行。

📖 **[操作手冊（含圖解）](docs/MANUAL.md)**

![畫面](docs/images/src/nav_06_navigating.png)

---

## 目錄

- [功能](#功能)
- [系統需求](#系統需求)
- [取得程式](#取得程式)
- [快速開始](#快速開始)
- [連線設定說明](#連線設定說明)
- [Nav2 導航模式](#nav2-導航模式)
- [SLAM 建圖模式（遙控）](#slam-建圖模式遙控)
- [地圖畫面操作](#地圖畫面操作)
- [疑難排解](#疑難排解)
- [用 WSL 的 Nav2 模擬練習](#用-wsl-的-nav2-模擬練習)
- [訂閱與發布的 Topic](#訂閱與發布的-topic)
- [已知限制](#已知限制)
- [開發](#開發)
- [版本歷史](#版本歷史)
- [授權](#授權)

---

## 功能

- **地圖顯示**：`/map`、Global／Local Costmap、LiDAR `/scan`、機器人 footprint、Nav2 規劃路徑、TF 座標軸
- **完整 TF 樹**：任何 frame 都能當 Fixed Frame；圖層找不到 TF 時會在畫面上警告，不會畫在錯的位置
- **Nav2 導航**（真正的 ROS 2 action，可看到每個目標的執行狀態）：
  - 2D Pose Estimate（設定初始位置）
  - Nav2 Goal（`/navigate_to_pose`）
  - Waypoint Following（`/follow_waypoints`）：依序抵達每個巡航點
  - Nav Through Poses（`/navigate_through_poses`）：平順通過所有巡航點
  - 取消導航
- **安全的鍵盤遙控**：放開按鍵就停、視窗失焦自動煞車、程式卡住時 DDS 執行緒自己送出停止指令
- **儲存地圖**：SLAM 建圖完成後，直接把地圖存到機器人上（`.yaml` + `.pgm`）
- **同時支援 Fast DDS 和 Cyclone DDS 機器人**（已實測跨主機）
- **一鍵設定 Windows 防火牆**

---

## 系統需求

| 項目 | 需求 |
| :--- | :--- |
| 作業系統 | Windows 10 或 11（64 位元） |
| 顯示 | 有正常驅動的顯示卡（DirectX 12、Vulkan 或 OpenGL 任一可用） |
| 網路 | 和機器人在同一個網段，且網路允許 **multicast**（DDS 用它自動找到機器人） |
| 機器人 | ROS 2 Humble、Iron 或 Jazzy，RMW 為 Fast DDS 或 Cyclone DDS |

---

## 取得程式

### 直接使用執行檔

把 `ros2-dds-viewer.exe` 複製到任意資料夾後雙擊執行，不需要安裝。

> 從網路下載的 exe 第一次開啟時，Windows SmartScreen 可能顯示「Windows 已保護您的電腦」，按「其他資訊 → 仍要執行」即可（程式沒有數位簽章）。

### 自行編譯

需要 [Rust](https://rustup.rs/) 1.88 以上：

```powershell
git clone <此 repo 網址>
cd ros2-dds-viewer
git checkout rust-rewrite
cargo build --release
```

產物在 `target\release\ros2-dds-viewer.exe`，這一個檔案就是完整程式。

---

## 快速開始

> 每個步驟的圖解請見[操作手冊](docs/MANUAL.md)。

1. 確認機器人端已經啟動（例如 Nav2 bringup），並記下機器人的 **ROS_DOMAIN_ID** 和 **RMW**（見下方[如何查機器人的設定](#如何查機器人的設定)）。
2. 執行 `ros2-dds-viewer.exe`。
3. 在左側「連線設定」填入和機器人相同的設定，按 **▶ 連線**。
4. 第一次使用如果看到「⚠ 尚未設定防火牆規則」，按 **🛡 允許此程式通過防火牆**，在 UAC 視窗按「是」。
5. 右側「系統日誌」會陸續出現「收到 /map」「收到 /tf」等訊息，地圖出現在中間。
6. 使用 Nav2 導航模式時，先用 **📍 2D Pose Estimate** 在地圖上設定機器人位置，其他導航功能才會解鎖。

---

## 連線設定說明

| 欄位 | 說明 |
| :--- | :--- |
| **本機網卡** | 和機器人同網段的那張網卡。預設「自動（所有可用網卡）」通常就可以；電腦有多張網卡（Wi-Fi + 有線、VPN、WSL）而連不上時，改選特定網卡。斷線的網卡會自動排除，不會出現在清單中。 |
| **ROS_DOMAIN_ID** | 0–232，必須和機器人相同。機器人沒設定時是 0。 |
| **機器人 RMW** | 機器人使用的 DDS：Fast DDS 或 Cyclone DDS。**這個一定要選對**，選錯時地圖和遙控仍正常，但 Nav2 導航指令不會有回應。 |
| **Nav2 版本** | Humble，或 Iron / Jazzy。兩者的 Waypoint Following 訊息格式不同。 |
| **/cmd_vel 型別** | 一般選 Twist。Jazzy 若設定了 `enable_stamped_cmd_vel: true`（或機器人底盤要求 TwistStamped）才選 TwistStamped。 |
| **模式** | **Nav2 導航**：設定位置、下達導航目標。**SLAM 建圖**：即時看地圖並用鍵盤遙控。 |

連線中無法修改設定；要更改請先按 **⏹ 中斷連線**，改好再重新連線。

### 如何查機器人的設定

在機器人（或它的 SSH 終端機）上執行：

```bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  RMW=${RMW_IMPLEMENTATION:-預設}"
```

- `RMW` 顯示 `rmw_fastrtps_cpp` 或「預設」→ 選 **Fast DDS**（Humble、Iron、Jazzy 的預設都是 Fast DDS）
- `RMW` 顯示 `rmw_cyclonedds_cpp` → 選 **Cyclone DDS**
- 也可以看機器人的 `~/.bashrc` 或 launch 腳本裡有沒有 `export RMW_IMPLEMENTATION=...`

---

## Nav2 導航模式

### 1. 設定初始位置（2D Pose Estimate）

剛連線時只會顯示靜態地圖，HUD 顯示「定位：未定位」，導航功能是鎖住的。

1. 按 **📍 2D Pose Estimate (/initialpose)**。
2. 在地圖上機器人實際所在的位置**按住滑鼠左鍵**，往機器人面向的方向**拖曳**，畫面會出現箭頭。
3. 放開滑鼠，位置就送出給 AMCL。

完成後 costmap、雷射、路徑等動態圖層會出現，導航按鈕也會解鎖。之後若 AMCL 定位跑掉，可以隨時再設定一次。

### 2. 單點導航（Nav2 Goal）

1. 按 **🎯 Nav2 Goal (/navigate_to_pose)**。
2. 在目標位置按住左鍵、拖曳出機器人抵達時要面向的方向、放開。
3. 上方狀態列會依序顯示：目標已接收 → 導航執行中 → 已抵達目標（或失敗、已取消）。

### 3. 多點巡航

1. 按 **➕ 新增巡航點**，在地圖上逐一「按住、拖曳方向、放開」加入巡航點（W1、W2…）。這個工具會保持啟用，可以連續加入多個點；按 `Esc` 或再按一次按鈕結束。
2. 選擇執行方式：
   - **🚩 Waypoint Following**：依序抵達每個點，在每個點都會停下（適合每點要做事的巡檢任務）
   - **🚀 Nav Through Poses**：平順通過所有點，中途不停（適合走一條路線）
3. 所有點都完成時才會顯示「所有巡航點都已完成」。**🧹 清空** 可清除巡航點。

巡航點以 map frame 座標儲存，切換 Fixed Frame 不會影響它們的實際位置。

### 4. 取消導航

按 **🛑 取消導航 (Cancel All)**，會取消機器人上所有進行中的導航目標，狀態列顯示「導航已取消」。

### 導航狀態說明

| 狀態 | 意思 |
| :--- | :--- |
| 📍 目標已接收 (ACCEPTED) | Nav2 收到目標 |
| 🔄 導航執行中 (EXECUTING) | 機器人正在移動 |
| ⏳ 取消中 (CANCELING) | 正在停止 |
| 🎉 已抵達目標 / 所有巡航點都已完成 (SUCCEEDED) | 完成 |
| 🛑 導航已取消 (CANCELED) | 被取消（由你或其他程式） |
| ⚠️ 導航失敗 (ABORTED) | 找不到路徑、被障礙物卡住，或被新的目標取代 |
| 5 秒內沒有回應 | 見[疑難排解](#nav2-導航指令沒有反應) |

---

## SLAM 建圖模式（遙控）

連線前在「模式」選 **🗺️ SLAM 建圖**。這個模式直接顯示所有圖層（不需要先定位），左側出現遙控面板。

| 操作 | 效果 |
| :--- | :--- |
| `↑` / `↓` | 前進 / 後退 |
| `←` / `→` | 左轉 / 右轉 |
| 同時按兩個方向鍵 | 例如 `↑` + `←`：邊前進邊左轉 |
| 按住畫面上的方向按鈕 | 和方向鍵相同 |
| `空白鍵` 或 **🛑 煞車** | 立即停止 |

- **線速** 0.01–0.26 m/s（預設 0.20），**角速** 0.1–2.84 rad/s（預設 0.50），可用滑桿調整。上限依 TurtleBot3 規格設定。
- **放開就停**：按鍵或按鈕放開時立即送出停止指令。
- **失焦煞車**：切換到其他視窗時自動停止。
- **Deadman**：按住期間每 0.1 秒重送一次指令；如果介面卡住超過 0.4 秒，背景的 DDS 執行緒會自動送出停止指令。
- 只發布 `/cmd_vel` 一個 topic。

> 遙控只在 SLAM 建圖模式提供，避免和 Nav2 的速度指令互相干擾。

### 儲存地圖

建好地圖後，在遙控面板下方的「💾 儲存地圖」區塊：

1. 在「儲存位置（機器人上的路徑）」輸入路徑，預設是 `/home/ros2bot/`。
2. 按 **💾 儲存地圖**。
3. 日誌顯示「地圖已儲存到機器人」與完整檔名即完成。

地圖存在**機器人上**，不是這台 Windows 電腦，會產生 `.yaml` 和 `.pgm` 兩個檔案，可以直接給 Nav2 的 map_server 使用。

| 輸入 | 實際產生的檔案 |
| :--- | :--- |
| `/home/ros2bot/`（以 `/` 結尾） | `/home/ros2bot/map_20261211_153045.yaml`、`.pgm`（自動以日期時間命名） |
| `/home/ros2bot/lab` | `/home/ros2bot/lab.yaml`、`lab.pgm` |
| `/home/ros2bot/lab.yaml` | 同上（副檔名會自動去掉，不會變成 `lab.yaml.yaml`） |

- 必須是以 `/` 開頭的完整路徑；`~` 不會被展開。
- 資料夾必須已經存在，且機器人上執行 Nav2 的使用者有寫入權限。
- 這個功能呼叫機器人上 Nav2 的 `/map_saver/save_map` 服務。Nav2 的 SLAM 模式（`slam:=True`）會自動啟動 `map_saver_server`；如果機器人用其他方式建圖，請另外執行 `ros2 run nav2_map_server map_saver_server` 並設為 active。15 秒內沒有回應時會顯示提示。

---

## 地圖畫面操作

| 操作 | 效果 |
| :--- | :--- |
| 滾輪 | 以游標位置為中心縮放 |
| 右鍵或中鍵拖曳 | 平移 |
| 左鍵拖曳（沒有選工具時） | 平移 |
| `Shift` + 左鍵拖曳 | 旋轉地圖 |
| `F` 或 **🎥 重置為地圖全覽** | 回到整張地圖的視角 |
| `Esc` | 取消目前選的工具 |

畫面上方的 HUD 顯示 Fixed Frame、縮放、旋轉角度、模式、定位狀態、AMCL 位置、巡航點數量和目前工具。

### 圖層與 Fixed Frame

左下角「圖層與視角」可以個別開關圖層：

| 圖層 | 來源 | 預設 |
| :--- | :--- | :--- |
| 🗺️ 靜態地圖 | `/map`（含 `/map_updates`） | 開 |
| 🌐 Global Costmap | `/global_costmap/costmap` | 關 |
| ⚡ Local Costmap | `/local_costmap/costmap` | 開 |
| 📐 Footprint | `/local_costmap/published_footprint`（沒有時用 global 的） | 開 |
| 🟢 Nav2 路徑 | `/plan`、`/received_global_plan`、`/path` | 開 |
| 🟡 LiDAR | `/scan` | 開 |
| 格線 | 每格 1 公尺 | 開 |

**Fixed Frame** 下拉選單會列出 TF 樹中所有 frame。選 `odom` 或 `base_link` 時，畫面會跟著該 frame 移動。如果某個圖層的 frame 和 Fixed Frame 之間沒有 TF，該圖層不會顯示，HUD 會出現「⚠ 找不到 TF」。

---

## 疑難排解

### 完全收不到資料（日誌沒有「收到 /map」）

依序檢查：

1. **防火牆**：左側有「⚠ 尚未設定防火牆規則」時，按 **🛡 允許此程式通過防火牆**。規則綁定 exe 的路徑，**把 exe 搬到別的資料夾後要重新設定**。
2. **ROS_DOMAIN_ID** 和機器人是否相同。
3. **網卡**：改選和機器人同網段的那張（例如機器人是 `192.168.1.x`，就選 `192.168.1.x` 的網卡）。
4. **同網段**：在 PowerShell 執行 `ping <機器人 IP>`，確認網路是通的。
5. **Multicast**：DDS 用 multicast 自動找到機器人。部分 Wi-Fi 路由器（特別是開啟「AP 隔離」或「訪客網路」時）、企業網路、VPN 會擋 multicast。可以改用有線網路或手機熱點測試。

### 有地圖，但 Nav2 導航指令沒有反應

送出目標 5 秒後，日誌出現「5 秒內沒有回應：請確認 Nav2 已啟動，以及連線設定中的『機器人 RMW』是否正確」：

1. **機器人 RMW 選錯**最常見。中斷連線、改選另一個 RMW 再試（見[如何查機器人的設定](#如何查機器人的設定)）。
2. 機器人上的 Nav2 是否已完全啟動（`ros2 lifecycle get /bt_navigator` 應該是 `active`）。
3. Waypoint Following 失敗但單點導航正常：檢查「Nav2 版本」是否選對。

### 地圖或雷射沒出現在正確位置

- HUD 出現「⚠ 找不到 TF」：機器人沒有發布該 frame 到 Fixed Frame 的 TF。Nav2 導航模式下還沒做 2D Pose Estimate 時，AMCL 不會發布 `map → odom`，雷射和機器人位置就不會顯示。
- 試著把 Fixed Frame 改成 `odom` 確認 TF 樹的其他部分是否正常。

### 中文顯示成方框

程式使用 Windows 內建的微軟正黑體（`msjh.ttc`）或微軟雅黑（`msyh.ttc`）。精簡版或部分英文版 Windows 若沒有這些字型，請從「設定 → 時間與語言 → 語言」加入中文語言套件。

### 程式打不開或畫面全黑

通常是顯示卡驅動問題（沒有驅動的電腦、部分虛擬機）。請更新顯示卡驅動。

### 機器人上 `ros2 node list` 看不到 viewer

Humble 機器人的已知現象，見[已知限制](#已知限制)，不影響任何功能。

---

## 用 WSL 的 Nav2 模擬練習

沒有實體機器人時，可以用 WSL 裡的 Nav2 TurtleBot3 模擬練習。已在 Windows 11 + WSL2 Ubuntu 22.04 + ROS 2 Humble 實測，WSL 預設的網路模式就能直接連線。

在 WSL 終端機：

```bash
cd /mnt/c/<repo 所在路徑>/ros2-dds-viewer
bash scripts/wsl/tb3_nav.sh     # 導航：已有地圖 + AMCL
bash scripts/wsl/tb3_slam.sh    # 建圖：slam_toolbox，可練習遙控與儲存地圖
```

兩個腳本都可以加參數 `[domain_id] [fastdds|cyclone]`，預設是 0 和 fastdds。一次只能執行其中一個（Gazebo 會佔用同一個 port）。

在 Windows 開啟 viewer，設定：

| 欄位 | 值 |
| :--- | :--- |
| 本機網卡 | `192.168.x.x — vEthernet (WSL ...)` 那張（建議） |
| ROS_DOMAIN_ID | 0（WSL 沒設定時） |
| 機器人 RMW | Fast DDS |
| Nav2 版本 | Humble |
| 模式 | Nav2 導航（`tb3_nav.sh`）或 SLAM 建圖（`tb3_slam.sh`） |

導航模擬：按「連線」後，用 2D Pose Estimate 把機器人放到 Gazebo 中機器人的位置（模擬的起點在 map 座標約 (-2.0, -0.5)，也就是地圖中央偏左；方向朝右），就可以下達導航目標。
建圖模擬：按「連線」後用方向鍵開著機器人繞一圈，地圖會逐漸擴大，完成後可以試試「儲存地圖」（WSL 中可存到 `/tmp/` 或 `/home/<你的 WSL 使用者>/`）。

> 想測試 Cyclone DDS：先在 WSL 安裝 `sudo apt install ros-humble-rmw-cyclonedds-cpp`，再執行 `bash scripts/wsl/tb3_slam.sh 0 cyclone`，viewer 改選 Cyclone DDS。

---

## 訂閱與發布的 Topic

| Topic / Action | 型別 | 方向 |
| :--- | :--- | :--- |
| `/map`、`/map_updates` | `nav_msgs/OccupancyGrid`、`map_msgs/OccupancyGridUpdate` | 訂閱 |
| `/global_costmap/costmap`、`/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | 訂閱 |
| `/scan` | `sensor_msgs/LaserScan` | 訂閱 |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | 訂閱 |
| `/local_costmap/published_footprint`、`/global_costmap/published_footprint` | `geometry_msgs/PolygonStamped` | 訂閱 |
| `/plan`、`/received_global_plan`、`/path` | `nav_msgs/Path` | 訂閱 |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | 訂閱 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 發布（固定 `map` frame） |
| `/cmd_vel` | `geometry_msgs/Twist` 或 `TwistStamped` | 發布（僅 SLAM 建圖模式） |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Action client |
| `/follow_waypoints` | `nav2_msgs/action/FollowWaypoints` | Action client |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | Action client |
| `/map_saver/save_map` | `nav2_msgs/srv/SaveMap` | Service client（儲存地圖） |

地圖類 topic 會同時用 Reliable + TransientLocal 和 BestEffort 兩種 QoS 訂閱，不論機器人端怎麼設定都收得到。

---

## 已知限制

- **尚未在實體機器人上驗證**。已測過：本機模擬機器人，以及 WSL 中 ROS 2 Humble 的 Nav2（Fast DDS 和 Cyclone DDS，跨主機）。
- **沒有固定 Peer IP 設定**：只能靠 multicast 找到機器人，網路擋 multicast 時無法連線（舊版 Python 程式透過 CycloneDDS 設定檔可以指定 Peer，這版目前做不到）。
- **「機器人 RMW」必須手動選對**，選錯時導航指令沒有反應。
- **Humble 機器人上 `ros2 node list` 看不到 viewer**，機器人端 log 會出現 `sequence size exceeds remaining buffer`（Fast DDS）或 `invalid data size`（Cyclone DDS）。原因是 ROS 節點資訊的格式在編譯時決定，目前使用 Iron 以後的格式。只影響節點列表，不影響 topic、導航和遙控。
- **Nav2 Kilted 以後**的版本未驗證。
- 只有 2D 俯視圖，沒有 3D 顯示。

---

## 開發

### 專案結構

```
src/
  main.rs       程式進入點、視窗設定
  app.rs        介面：連線設定、導航、遙控、日誌
  view.rs       地圖畫面：圖層繪製、縮放平移旋轉、選取位置
  dds.rs        DDS 背景執行緒：訂閱、發布、action client、deadman
  msgs.rs       ROS 2 訊息型別（CDR 序列化）
  tf.rs         TF 樹與座標轉換
  colors.rs     地圖與 costmap 配色
  firewall.rs   Windows 防火牆規則
  fonts.rs      載入中文字型
tests/
  loopback.rs        端對端測試（透過真正的 DDS 連到模擬機器人）
  common/mock.rs     模擬 Nav2 機器人
  real_robot.rs      對真實 ROS 2 系統的測試（預設略過）
scripts/wsl/
  tb3_nav.sh         WSL 的 Nav2 導航模擬
  tb3_slam.sh        WSL 的 SLAM 建圖模擬
docs/
  MANUAL.md          操作手冊
  images/            手冊圖片（src/ 為原始截圖）
  tools/annotate.ps1 依 annotations.json 在截圖上畫標註
examples/
  mock_robot.rs      單獨執行的模擬機器人
  probe_nav2.rs      檢查和真實 ROS 2 系統的相容性
```

### 測試

```powershell
cargo test
```

包含單元測試（TF、座標投影、配色、訊息）和端對端測試。端對端測試會在本機啟動模擬機器人，驗證地圖、TF、三種導航 action、取消、deadman 和 initial pose。每個測試使用獨立的 Domain ID（61–67），不會干擾區網上的機器人。

### 不接機器人試用介面

```powershell
cargo run --example mock_robot -- 7
```

另開一個 PowerShell：

```powershell
$env:ROS2_VIEWER_AUTOCONNECT = "7"; cargo run
```

模擬機器人會發布地圖、costmap、雷射、TF、路徑，並提供三個 Nav2 action server。`ROS2_VIEWER_AUTOCONNECT` 讓 viewer 啟動時自動用該 Domain 連線；再加上 `$env:ROS2_VIEWER_MODE = "mapping"` 會進入 SLAM 建圖模式。

`mock_robot` 的參數：`[domain_id] [humble|jazzy] [fastdds|cyclone]`。

### 檢查和真實 ROS 2 系統的相容性

```powershell
cargo run --example probe_nav2 -- <domain_id> <fastdds|cyclone> [humble|jazzy] [網卡IP]
```

依序檢查 topic、NavigateToPose、FollowWaypoints、取消和遙控。對方需要有 Nav2 action server，並發布 `std_msgs/String` 的 `/probe_heartbeat`，用來分辨「網路不通」和「導航指令不通」：

```bash
ros2 topic pub /probe_heartbeat std_msgs/msg/String "data: alive"
```

---

## 版本歷史

| 版本 | 分支 | 說明 |
| :--- | :--- | :--- |
| v5.0 | `rust-rewrite` | Rust 重寫（egui + RustDDS），單一執行檔，修正多項導航與遙控問題 |
| v2.0 | `v2.0` | Python 後端 + 瀏覽器前端 |
| v1.x–v4.0 | `main` | PyQt6 + CycloneDDS 桌面版 |

### v5.0 修正的問題

- DDS 執行緒不再直接操作介面，不會因跨執行緒存取而當機
- 導航狀態只追蹤自己送出的目標：Waypoint Following 不會在第一個點完成時被誤判為全部完成
- 狀態碼對應修正（5 = 已取消、6 = 失敗，舊版兩者寫反）
- 導航目標只透過 action 送出，不再同時發布 `/goal_pose` 造成重複導航
- `/cmd_vel` 只發布一個 topic（舊版同時發布 6 個，包含 `/cmd_vel_nav`），並加上 deadman 安全機制
- 地圖以 GPU 貼圖繪製一次（舊版重複繪製 16 次，透明度疊加導致顏色錯誤）
- 不再以 2 ms 輪詢；`/map` 不再以三種 QoS 重複訂閱；不再把 `costmap_raw` 誤當成 OccupancyGrid
- Domain ID 可設定（舊版的發布端固定為 0）
- 防火牆改為程式規則，涵蓋所有 Domain 使用的 port（舊版只開 7400–7600）
- 自動略過 Windows 斷線網卡的 169.254.x.x 位址（否則 DDS 無法啟動）
- 不再把編譯產物 commit 進 repo（舊版 `dist/` 約 247 MB）

---

## 授權

[GNU General Public License v3.0](LICENSE)
