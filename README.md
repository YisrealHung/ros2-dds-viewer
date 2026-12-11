# ROS 2 DDS Viewer & Nav2 Controller

![License: GPLv3](https://img.shields.io/badge/License-GPLv3-blue.svg)
![Rust](https://img.shields.io/badge/Rust-2024-orange.svg)
![Platform](https://img.shields.io/badge/Platform-Windows%2010%2F11-0078D6.svg)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Iron%20%7C%20Jazzy-22314E.svg)

在 Windows 上看 ROS 2 機器人的地圖、雷射、costmap 和 Nav2 規劃路徑，也可以直接下導航目標、用鍵盤遙控機器人建圖。

電腦不用裝 ROS 2、Python 或 WSL，整個程式就是一個 `ros2-dds-viewer.exe`（約 16 MB），複製過去就能用。

操作步驟和截圖說明請看[操作手冊](docs/MANUAL.md)。

![畫面](docs/images/src/nav_06_navigating.png)

## 目錄

- [功能](#功能)
- [系統需求](#系統需求)
- [下載與編譯](#下載與編譯)
- [快速開始](#快速開始)
- [連線設定](#連線設定)
- [Nav2 導航](#nav2-導航)
- [SLAM 建圖與遙控](#slam-建圖與遙控)
- [地圖畫面操作](#地圖畫面操作)
- [疑難排解](#疑難排解)
- [用 WSL 模擬練習](#用-wsl-模擬練習)
- [訂閱與發布的 Topic](#訂閱與發布的-topic)
- [已知限制](#已知限制)
- [開發](#開發)
- [版本歷史](#版本歷史)
- [授權](#授權)

## 功能

- 顯示 `/map`、global／local costmap、`/scan`、footprint、Nav2 路徑和 TF。Fixed Frame 可以選 TF 樹裡任何一個 frame；找不到 TF 的圖層不會亂畫，HUD 會提示。
- Nav2 導航：2D Pose Estimate、Nav2 Goal、Waypoint Following、Nav Through Poses、取消導航。都是走 ROS 2 action，所以看得到每個目標的狀態。
- SLAM 建圖時用鍵盤或按鈕遙控。放開就停，切到別的視窗也會自動煞車。
- 建好的地圖可以直接存到機器人上（`.yaml` + `.pgm`）。
- 機器人用 Fast DDS 或 Cyclone DDS 都可以，兩種都跨主機測過。
- 程式內可以一鍵加入 Windows 防火牆規則。
- 介面有中文和英文，左上角可以切換，程式會記住上次的選擇。電腦沒有中文字型時會自動用英文。

## 系統需求

| 項目 | 需求 |
| :--- | :--- |
| 作業系統 | Windows 10 / 11，64 位元 |
| 顯示卡 | 驅動正常即可（DirectX 12、Vulkan、OpenGL 其中一種能用） |
| 網路 | 和機器人同網段，而且沒有擋 multicast |
| 機器人 | ROS 2 Humble、Iron 或 Jazzy，RMW 為 Fast DDS 或 Cyclone DDS |

## 下載與編譯

到 [Releases](https://github.com/YisrealHung/ros2-dds-viewer/releases) 下載 `ros2-dds-viewer.exe`，放在任何資料夾都可以，雙擊就會執行。

exe 沒有數位簽章，第一次開可能會跳出 SmartScreen「Windows 已保護您的電腦」，按「其他資訊」再按「仍要執行」。

想自己編譯的話，需要 [Rust](https://rustup.rs/) 1.88 以上：

```powershell
git clone https://github.com/YisrealHung/ros2-dds-viewer.git
cd ros2-dds-viewer
cargo build --release
```

編好的檔案在 `target\release\ros2-dds-viewer.exe`。

## 快速開始

1. 先把機器人端跑起來（例如 Nav2 bringup），並查好機器人的 `ROS_DOMAIN_ID` 和 RMW，查法見[這裡](#查機器人的設定)。
2. 開啟 `ros2-dds-viewer.exe`。
3. 左邊「連線設定」填成跟機器人一樣，按「連線」。
4. 第一次用時，如果左邊出現「尚未設定防火牆規則」，按「允許此程式通過防火牆」，UAC 視窗按「是」。
5. 右邊的日誌會開始出現「收到 /map」「收到 /tf」，地圖就會顯示在中間。
6. Nav2 導航模式要先做一次 2D Pose Estimate，其他導航按鈕才會解鎖。

## 連線設定

| 欄位 | 說明 |
| :--- | :--- |
| 本機網卡 | 預設「自動（所有可用網卡）」。電腦有好幾張網卡（Wi-Fi、有線、VPN、WSL）時，如果連不上，就改選跟機器人同網段的那張。斷線的網卡不會列出來。 |
| ROS_DOMAIN_ID | 0–232，要跟機器人一樣。機器人沒設的話就是 0。 |
| 機器人 RMW | Fast DDS 或 Cyclone DDS。這個選錯的話，地圖和遙控還是會動，但導航指令不會有反應。 |
| Nav2 版本 | Humble，或 Iron / Jazzy。兩邊 Waypoint Following 的訊息格式不一樣。 |
| /cmd_vel 型別 | 通常選 Twist。機器人設了 `enable_stamped_cmd_vel: true`，或底盤要吃 TwistStamped 時才改。 |
| 模式 | Nav2 導航：設定位置、下導航目標。SLAM 建圖：看即時地圖、遙控、存地圖。 |

連線中不能改設定，要改請先按「中斷連線」。

### 查機器人的設定

在機器人上（或 SSH 進去）執行：

```bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  RMW=${RMW_IMPLEMENTATION:-預設}"
```

RMW 顯示 `rmw_fastrtps_cpp` 或「預設」就選 Fast DDS（Humble、Iron、Jazzy 預設都是它），顯示 `rmw_cyclonedds_cpp` 就選 Cyclone DDS。也可以翻一下機器人的 `~/.bashrc` 或 launch 腳本，看有沒有 `export RMW_IMPLEMENTATION=...`。

## Nav2 導航

剛連上時只有靜態地圖，導航按鈕是鎖住的，要先告訴 AMCL 機器人在哪裡。

**設定初始位置**：按「2D Pose Estimate」，在地圖上機器人的位置按住左鍵，往車頭方向拖，放開就送出。之後 costmap、雷射、路徑會出現，導航按鈕也會解鎖。定位跑掉時可以隨時重做。

**單點導航**：按「Nav2 Goal」，在目標位置按住左鍵，拖出抵達時要面向的方向，放開。上方狀態列會依序顯示已接收、執行中、已抵達（或失敗、已取消）。

**多點巡航**：按「新增巡航點」，在地圖上一個一個用同樣的方式加點（W1、W2…）。這個工具會一直保持，要結束就按 `Esc` 或再按一次按鈕。加好後選一種執行方式：

- Waypoint Following：每個點都停一下，適合每個點要做事的巡檢。
- Nav Through Poses：一路順順地經過所有點，不會停。

全部點都走完才會顯示「所有巡航點都已完成」。「清空」會刪掉所有巡航點。巡航點用 map 座標存，換 Fixed Frame 不影響位置。

**取消**：按「取消導航 (Cancel All)」，會取消機器人上所有正在跑的導航目標。

狀態列可能出現的狀態：

| 狀態 | 意思 |
| :--- | :--- |
| 目標已接收 (ACCEPTED) | Nav2 收到目標了 |
| 導航執行中 (EXECUTING) | 機器人在移動 |
| 取消中 (CANCELING) | 正在停下來 |
| 已抵達目標 (SUCCEEDED) | 完成 |
| 導航已取消 (CANCELED) | 被取消（可能是你，也可能是別的程式） |
| 導航失敗 (ABORTED) | 找不到路、被卡住，或被新的目標蓋掉 |
| 5 秒內沒有回應 | 見[疑難排解](#有地圖但導航指令沒反應) |

## SLAM 建圖與遙控

連線前把「模式」切到 SLAM 建圖。這個模式不用先定位，所有圖層會直接顯示，左邊會出現遙控面板。

| 按鍵 | 動作 |
| :--- | :--- |
| `↑` / `↓` | 前進 / 後退 |
| `←` / `→` | 左轉 / 右轉 |
| 兩個方向鍵一起按 | 例如 `↑` + `←` 是邊走邊左轉 |
| `空白鍵` | 煞車 |

畫面上的方向按鈕效果一樣，按住才會動。線速可調 0.01–0.26 m/s（預設 0.20），角速 0.1–2.84 rad/s（預設 0.50），上限照 TurtleBot3 的規格。

幾個安全上的設計：

- 放開按鍵或按鈕馬上送停止指令。
- 視窗失去焦點就煞車。
- 按住時每 0.1 秒重送一次指令；介面卡住超過 0.4 秒，背景的 DDS 執行緒會自己送停止。
- 只發布 `/cmd_vel` 這一個 topic。

遙控只在 SLAM 模式有，免得跟 Nav2 送出的速度指令打架。

### 儲存地圖

建好地圖後，在遙控面板下面的「儲存地圖」填路徑，按「儲存地圖」，日誌出現「地圖已儲存到機器人」和完整檔名就完成了。

檔案是存在機器人上，不是存在這台 Windows 電腦。會產生 `.yaml` 和 `.pgm` 兩個檔案，可以直接給 Nav2 的 map_server 用。

| 填入 | 產生的檔案 |
| :--- | :--- |
| `/home/ros2bot/`（`/` 結尾） | `/home/ros2bot/map_20261211_153045.yaml` 和 `.pgm`，用日期時間命名 |
| `/home/ros2bot/lab` | `/home/ros2bot/lab.yaml` 和 `lab.pgm` |
| `/home/ros2bot/lab.yaml` | 同上，副檔名會自動去掉 |

注意：

- 路徑要從 `/` 開始寫完整，`~` 不會展開。
- 資料夾要先存在，而且機器人上跑 Nav2 的使用者要有寫入權限。
- 存圖是呼叫機器人上的 `/map_saver/save_map` 服務。用 Nav2 的 `slam:=True` 建圖時，`map_saver_server` 會自動啟動；用其他方式建圖的話，要另外執行 `ros2 run nav2_map_server map_saver_server` 並設成 active。15 秒沒回應會跳提示。

## 地圖畫面操作

| 操作 | 效果 |
| :--- | :--- |
| 滾輪 | 以游標為中心縮放 |
| 右鍵或中鍵拖曳 | 平移 |
| 左鍵拖曳（沒選工具時） | 平移 |
| `Shift` + 左鍵拖曳 | 旋轉 |
| `F` 或「重置為地圖全覽」 | 回到看得到整張地圖的視角 |
| `Esc` | 取消目前的工具 |

上方的 HUD 會顯示 Fixed Frame、縮放、旋轉、模式、定位狀態、AMCL 位置、巡航點數和目前工具。

左下角可以開關各個圖層：

| 圖層 | 來源 | 預設 |
| :--- | :--- | :--- |
| 靜態地圖 | `/map`、`/map_updates` | 開 |
| Global Costmap | `/global_costmap/costmap` | 關 |
| Local Costmap | `/local_costmap/costmap` | 開 |
| Footprint | `/local_costmap/published_footprint`，沒有就用 global 的 | 開 |
| Nav2 路徑 | `/plan`、`/received_global_plan`、`/path` | 開 |
| LiDAR | `/scan` | 開 |
| 格線 | 每格 1 公尺 | 開 |

Fixed Frame 的下拉選單會列出 TF 樹裡所有的 frame。選 `odom` 或 `base_link` 時畫面會跟著機器人動。某個圖層跟 Fixed Frame 之間沒有 TF 時，那個圖層就不畫，HUD 會顯示「找不到 TF」。

## 疑難排解

### 完全收不到資料

日誌一直沒出現「收到 /map」的話，照這個順序查：

1. 防火牆：左邊有「尚未設定防火牆規則」就按「允許此程式通過防火牆」。規則是綁 exe 的路徑，exe 搬到別的資料夾要重新設一次。
2. `ROS_DOMAIN_ID` 跟機器人一不一樣。
3. 網卡改選跟機器人同網段的那張。機器人是 `192.168.1.x`，就選 `192.168.1.x` 那張。
4. 在 PowerShell `ping <機器人 IP>`，確定網路是通的。
5. multicast 有沒有被擋。DDS 靠 multicast 找到對方，有些 Wi-Fi 路由器（尤其開了 AP 隔離或訪客網路）、公司網路、VPN 會擋。可以換有線或手機熱點試試。

### 有地圖但導航指令沒反應

送出目標 5 秒後，日誌出現「5 秒內沒有回應」：

1. 最常見的是「機器人 RMW」選錯。中斷連線，換另一個再試。
2. 確認機器人上的 Nav2 已經完全啟動，`ros2 lifecycle get /bt_navigator` 要是 `active`。
3. 單點導航可以、Waypoint Following 不行的話，檢查「Nav2 版本」。

### 地圖或雷射位置不對

HUD 出現「找不到 TF」，代表機器人沒發布那個 frame 到 Fixed Frame 的 TF。Nav2 模式還沒做 2D Pose Estimate 時，AMCL 不會發布 `map → odom`，雷射和機器人就不會出現。可以把 Fixed Frame 改成 `odom`，看 TF 樹其他部分是不是正常。

### 中文變成方框

程式用的是 Windows 內建的微軟正黑體（`msjh.ttc`）或微軟雅黑（`msyh.ttc`）。如果是精簡版或某些英文版 Windows 沒有這些字型，程式會自動改用英文介面；想用中文的話，到「設定 → 時間與語言 → 語言」加裝中文語言套件。也可以隨時按左上角的「English」切成英文。

### 程式打不開或畫面全黑

多半是顯示卡驅動的問題，常見於沒裝驅動的電腦或虛擬機。更新驅動通常就好了。

### 機器人上 `ros2 node list` 看不到 viewer

這是 Humble 機器人才有的現象，不影響功能，原因見[已知限制](#已知限制)。

## 用 WSL 模擬練習

手邊沒有機器人的話，可以用 WSL 跑 Nav2 的 TurtleBot3 模擬。我在 Windows 11 + WSL2 Ubuntu 22.04 + ROS 2 Humble 上測過，WSL 預設的網路模式就連得到。

在 WSL 終端機：

```bash
cd /mnt/c/<repo 的路徑>/ros2-dds-viewer
bash scripts/wsl/tb3_nav.sh     # 導航：已有地圖 + AMCL
bash scripts/wsl/tb3_slam.sh    # 建圖：slam_toolbox，可以練遙控和存地圖
```

兩個腳本都可以帶 `[domain_id] [fastdds|cyclone]`，預設是 0 和 fastdds。一次只能跑一個，Gazebo 會搶同一個 port。

viewer 這邊這樣設：

| 欄位 | 值 |
| :--- | :--- |
| 本機網卡 | `vEthernet (WSL ...)` 那張 |
| ROS_DOMAIN_ID | 0 |
| 機器人 RMW | Fast DDS |
| Nav2 版本 | Humble |
| 模式 | 跑 `tb3_nav.sh` 選 Nav2 導航，跑 `tb3_slam.sh` 選 SLAM 建圖 |

導航模擬連上後，用 2D Pose Estimate 把機器人放在地圖中間偏左（map 座標大約 (-2.0, -0.5)），車頭朝右，就可以下導航目標了。

建圖模擬連上後，用方向鍵開著機器人繞一圈，地圖會慢慢長出來。最後可以試著存地圖，WSL 裡可以存到 `/tmp/` 或 `/home/<WSL 使用者名稱>/`。

要測 Cyclone DDS 的話，先在 WSL 裝 `sudo apt install ros-humble-rmw-cyclonedds-cpp`，再跑 `bash scripts/wsl/tb3_slam.sh 0 cyclone`，viewer 改選 Cyclone DDS。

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
| `/cmd_vel` | `geometry_msgs/Twist` 或 `TwistStamped` | 發布（只在 SLAM 模式） |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Action client |
| `/follow_waypoints` | `nav2_msgs/action/FollowWaypoints` | Action client |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | Action client |
| `/map_saver/save_map` | `nav2_msgs/srv/SaveMap` | Service client |

地圖類的 topic 會同時用 Reliable + TransientLocal 和 BestEffort 兩種 QoS 訂閱，機器人那邊怎麼設都收得到。

## 已知限制

- 還沒在實體機器人上測過。目前測過的是本機的模擬機器人，以及 WSL 裡 ROS 2 Humble 的 Nav2（Fast DDS 和 Cyclone DDS 都有，跨主機）。
- 不能指定 Peer IP，只能靠 multicast 找機器人，網路擋 multicast 就連不上。舊的 Python 版可以透過 CycloneDDS 設定檔指定 Peer，這版還沒做。
- 「機器人 RMW」要自己選對，選錯導航不會動。
- Humble 機器人的 `ros2 node list` 看不到 viewer，機器人那邊的 log 會出現 `sequence size exceeds remaining buffer`（Fast DDS）或 `invalid data size`（Cyclone DDS）。原因是節點資訊的格式在編譯時就決定了，這版用的是 Iron 以後的格式。只影響節點列表，topic、導航、遙控都正常。
- Nav2 Kilted 之後的版本沒測過。
- 只有 2D 俯視圖，沒有 3D。

## 開發

### 專案結構

```
src/
  main.rs       程式進入點、視窗設定
  app.rs        介面：連線設定、導航、遙控、存地圖、日誌
  view.rs       地圖畫面：畫圖層、縮放平移旋轉、點選位置
  dds.rs        DDS 背景執行緒：訂閱、發布、action/service client、deadman
  msgs.rs       ROS 2 訊息型別（CDR 序列化）
  tf.rs         TF 樹和座標轉換
  colors.rs     地圖和 costmap 的配色
  firewall.rs   Windows 防火牆規則
  fonts.rs      載入中文字型
  i18n.rs       中英文介面切換
tests/
  loopback.rs        端對端測試，透過真的 DDS 連到模擬機器人
  common/mock.rs     模擬的 Nav2 機器人
  real_robot.rs      對真實 ROS 2 系統的測試，預設不跑
scripts/wsl/
  tb3_nav.sh         WSL 的 Nav2 導航模擬
  tb3_slam.sh        WSL 的 SLAM 建圖模擬
docs/
  MANUAL.md          操作手冊
  images/            手冊用的圖，src/ 是原始截圖
  tools/annotate.ps1 照 annotations.json 在截圖上畫標註
examples/
  mock_robot.rs      可以單獨執行的模擬機器人
  probe_nav2.rs      檢查跟真實 ROS 2 系統的相容性
assets/
  icon.ico、icon.png 程式圖示
  draw_icon.ps1      產生圖示（加 -Options 可比較各種配色）
build.rs             把圖示和版本資訊嵌進 exe
```

### 測試

```powershell
cargo test
```

包含單元測試（TF、座標投影、配色、訊息）和端對端測試。端對端測試會在本機開一個模擬機器人，測地圖、TF、三種導航 action、取消、deadman、initial pose 和存地圖。每個測試用不同的 Domain ID（61–69），不會干擾到區網上的機器人。

`tests/real_robot.rs` 是接真實機器人用的，要自己開：

```powershell
cargo test --test real_robot -- --ignored --nocapture
```

用環境變數 `ROS2_TEST_DOMAIN`、`ROS2_TEST_RMW`、`ROS2_TEST_IFACE`、`ROS2_TEST_MAP_PATH` 指定連線設定和存圖路徑。

### 不接機器人試介面

```powershell
cargo run --example mock_robot -- 7
```

另外開一個 PowerShell：

```powershell
$env:ROS2_VIEWER_AUTOCONNECT = "7"; cargo run
```

模擬機器人會發布地圖、costmap、雷射、TF、路徑，也有三個 Nav2 action server 和存圖服務。`ROS2_VIEWER_AUTOCONNECT` 讓 viewer 一開就用那個 Domain 連線，再加上 `$env:ROS2_VIEWER_MODE = "mapping"` 會直接進 SLAM 模式，`$env:ROS2_VIEWER_LANG = "en"`（或 `zh`）可以指定介面語言。

`mock_robot` 的參數是 `[domain_id] [humble|jazzy] [fastdds|cyclone]`。

### 檢查跟真實系統的相容性

```powershell
cargo run --example probe_nav2 -- <domain_id> <fastdds|cyclone> [humble|jazzy] [網卡IP]
```

會依序測 topic、NavigateToPose、FollowWaypoints、取消和遙控。對方要有 Nav2 的 action server，並發布 `std_msgs/String` 的 `/probe_heartbeat`，用來分辨是網路不通還是導航指令不通：

```bash
ros2 topic pub /probe_heartbeat std_msgs/msg/String "data: alive"
```

## 版本歷史

| 版本 | 分支 | 說明 |
| :--- | :--- | :--- |
| v5.x | `main` | Rust 重寫（egui + RustDDS），單一執行檔；v5.1 加入存地圖 |
| v2.0 | `v2.0` | Python 後端 + 瀏覽器前端 |
| v1.x–v4.0 | `v1.0` | PyQt6 + CycloneDDS 桌面版 |

v5.0 重寫時順便修掉的舊問題：

- DDS 執行緒直接操作介面，跨執行緒存取會當機。
- Waypoint Following 走到第一個點就被當成全部完成。現在只追蹤自己送出的目標。
- 狀態碼 5（已取消）和 6（失敗）寫反了。
- 導航目標同時用 action 和 `/goal_pose` 送，造成重複導航。現在只走 action。
- `/cmd_vel` 一次發布 6 個 topic（包括 `/cmd_vel_nav`），也沒有 deadman。
- 地圖重複畫了 16 次，透明度疊起來顏色會錯。
- 用 2 ms 輪詢；`/map` 用三種 QoS 重複訂閱；把 `costmap_raw` 當成 OccupancyGrid。
- 發布端的 Domain ID 寫死成 0。
- 防火牆只開 7400–7600，Domain 大一點就不夠。現在改成程式規則。
- Windows 斷線網卡的 169.254.x.x 位址會讓 DDS 起不來。
- 編譯產物 `dist/`（約 247 MB）被 commit 進 repo。

## 授權

[GNU General Public License v3.0](LICENSE)

---

Developed with Claude Opus 5.5
