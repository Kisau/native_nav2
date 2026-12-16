# u-corridor-nav2：Jetson 本機 ROS 2 Foxy 導航

完整的本機啟動、RViz 定位、分段送目標、監看與關閉指令，見 [2026-12-16 實際操作報告](docs/operation_report_2026-12-16.md)。
當天直線左右修正的數據與待測調校參數，見 [直線分析](docs/straight_line_analysis_2026-12-16.md)。

## 自動巡邏管理

新增 `patrol_manager`，依 YAML 路線逐點送 `NavigateToPose`，每點成功後才前往下一點，最後返回指定起點。失敗、定位或 Relay 診斷逾時、持續安全停止時會取消當前目標、停止巡邏並寫入 JSONL 紀錄。詳細設定、限制與操作見 [自動巡邏操作說明](docs/patrol_manager.md)。**範例路線的座標只是格式示範，必須依現場地圖與安全淨空修改。** 2026-12-16 左側走廊曾在 0.385 m 觸發安全停止，尚不能直接設定為完整環形巡邏。

先複製 `src/u_corridor_nav2/config/patrol_route.example.yaml`、填入本次地圖上的安全巡邏點和返回起點，再用下列指令驗證：

```bash
ros2 run u_corridor_nav2 patrol_manager --route /absolute/path/my_patrol.yaml --check
```

啟動 Nav2、在 RViz 完成 **2D Pose Estimate** 並確認雷射、定位與周圍安全後，在同一 ROS domain 的第二個終端機執行：

```bash
ros2 run u_corridor_nav2 patrol_manager --route /absolute/path/my_patrol.yaml \
  --arm --output /absolute/path/patrol_runs.jsonl
```

`--arm` 才允許送導航目標；完整 Launch 的 `enable_motion` 仍預設 `false`。巡邏管理程式不發布 `/cmd_vel` 或 `/nav2_cmd_vel`，所有移動仍由 Nav2 經 Velocity Relay 控制。第一次使用請在安全區以短路線測試，不要直接使用未通行的左側走廊。

此專案在 Jetson 本機的 Ubuntu 20.04 / ROS 2 Foxy 執行，不使用 Docker。啟動程式會載入地圖、X10 雷射、WheelTec 底盤 bridge、機器人 TF、AMCL 與 Nav2。預設地圖是 `maps/map_20261212_034225.yaml`。

Nav2 的速度先發布到 `/nav2_cmd_vel`。預設不接到底盤；只有啟動時指定 `enable_motion:=true`，才會透過本專案的 `velocity_relay` 將受限速的命令送到 `/cmd_vel`。

## 建置

本機需要 `/opt/ros/foxy`、`ros-foxy-navigation2`、`ros-foxy-nav2-bringup`、含 `lslidar_driver` 的工作區，以及含 `wheeltec_uart_bridge` 和 `u_corridor_patrol` 的工作區。這些是外部依賴，不隨本 repository 安裝；請按本機實際路徑載入其 `install/setup.bash`。

```bash
source /opt/ros/foxy/setup.bash
source /path/to/lidar_ws/install/setup.bash
source /path/to/native_slam/install/setup.bash
cd /path/to/native_nav2
colcon build --symlink-install --packages-select u_corridor_nav2
```

## 啟動前檢查

雷射使用 `eth1`、裝置 IP `192.168.1.200`、UDP 2368/2369；底盤設定為 `/dev/ttyACM0`、115200 baud。確認沒有另一份雷射驅動、底盤 bridge、SLAM 或巡檢程式佔用硬體。

```bash
ls -l /dev/ttyACM0
id -nG                    # 應包含 dialout
ip -brief addr show eth1
ping -c 2 192.168.1.200
```

## 啟動與使用

每次開新終端機都先載入同一套 Foxy 環境：

```bash
source /opt/ros/foxy/setup.bash
source /path/to/lidar_ws/install/setup.bash
source /path/to/native_slam/install/setup.bash
source /path/to/native_nav2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=42
```

本機同時有其他 ROS 2 程式時，上面兩個設定讓這套 Foxy 節點只在本機、獨立的 domain 42 通訊。啟動 launch、執行 `ros2 topic`／`ros2 action` 的每個終端機都要設定成相同值；雷射的乙太網路 UDP 連線不受 `ROS_LOCALHOST_ONLY` 影響。2026-12-15 曾因未隔離 DDS 通訊而卡在 `Configuring map_server`，RViz 無法顯示地圖；加入設定並重新啟動後，地圖已載入並在 RViz 顯示。若 Foxy 動作服務仍發現不到，可在所有本機 Foxy 終端機一致地改用未占用的 domain，例如 `ROS_DOMAIN_ID=43`，再重新啟動。

啟動硬體驅動以驗證地圖、定位與規劃；車子不會因 Nav2 目標而行駛：

```bash
ros2 launch u_corridor_nav2 native_nav2.launch.py use_rviz:=true
```

已確認場地安全、準備讓 Nav2 目標控制車子時：

```bash
ros2 launch u_corridor_nav2 native_nav2.launch.py use_rviz:=true enable_motion:=true
```

啟動後在 RViz 按 **2D Pose Estimate**，在地圖上按住車子的實際位置，朝車頭方向拖出箭頭並放開。AMCL 收到初始姿態後才會發布 `map → odom`；在此之前，global costmap 等待 `map` TF 是預期現象。等 Navigation 顯示 active、雷射點與地圖牆線大致對齊，再使用 **Navigation2 Goal** 設定目標。`enable_motion:=true` 時車子會行駛；預設模式不會。結束時在啟動 launch 的終端機按 Ctrl+C。

RViz 的 Navigation 2 面板可能顯示 `Navigation: active`、`Localization: inactive`。本專案用同一個 `lifecycle_manager_navigation` 管理 AMCL 與導航，沒有面板另外尋找的 `lifecycle_manager_localization`。AMCL 的實際狀態應以 lifecycle 服務及 `map → base_link` TF 判斷。

另一個已載入相同環境的終端機可檢查：

```bash
ros2 topic hz /x10/scan
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo map base_link
```

若要使用另一張地圖，確認 `.yaml` 的 `image` 路徑能找到 `.pgm`，啟動時指定 `map:=/absolute/path/map.yaml`。預設地圖由套件安裝目錄載入。

## 行駛模式的限制與保護

`velocity_relay` 只在 `enable_motion:=true` 時啟動，並且只有 `/x10/scan`、`/odom` 和 Nav2 速度命令都持續更新時才轉送非零速度。前進上限是 0.10 m/s、轉向上限是 0.12 rad/s，不轉送倒車速度。前方約 ±20° 內最近有效量測小於 0.65 m 時停止前進；周圍任何有效量測小於 0.40 m 時停止所有移動。雷射或里程計逾時 0.6 秒、Nav2 命令逾時 0.4 秒，或 `/cmd_vel` 出現另一個發布者時，也會送出零速度。底盤 bridge 另有 0.5 秒命令逾時。這些數值可在 `src/u_corridor_nav2/config/nav2_params.yaml` 的 `velocity_relay` 區塊調整。

目前候選 `navigate_with_recovery.xml` 行為樹：先規劃並追蹤；失敗時清除 costmap、等待 2 秒，最多重試兩次。原樹已另存 `navigate_with_recovery_baseline.xml`，含 Spin 與 6 次重試；候選組不載入 BackUp。完整恢復行為尚未做實車驗證。

`robot_radius: 0.25` m、膨脹半徑 0.45 m，以及 DWB 的加減速度仍是初始設定。URDF 車體碰撞盒的角落旋轉半徑約 0.30 m，已大於目前 `robot_radius`；下次進入狹窄走廊前應量測完整車體與輪子、修正 footprint，並核對雷射外參、里程計尺度與急停。

## 2026-12-14 本機驗證結果

- 地圖 864 × 782、解析度 0.05 m 載入成功；雷射 `/x10/scan` 約 12 Hz，里程計 `/odom` 約 20 Hz，`odom → base_link → laser_link` 與定位後的 `map → base_link` TF 可查到。
- 七個 Nav2 lifecycle 節點均進入 active。`ComputePathToPose`、直接 `FollowPath` 和短距離完整 `NavigateToPose` 都有成功結果。
- 實車低速前進測試約 8 cm；直接 `FollowPath` 前進約 37 cm。修改行為樹與局部控制器到點距離後，`enable_motion:=true` 的完整 `NavigateToPose` 一次成功，里程計前進約 37 cm，日誌顯示 `Reached the goal!` 和 `Navigation succeeded`。
- 停車後連續 5 秒觀測到 `/cmd_vel` 線速度及轉速皆為零，里程計線速度為零。本次只測鄰近直線目標，尚未測完整 U 型走廊、動態障礙與長距離定位精度。

## 2026-12-15 正方形實車測試

入口、底邊、右邊與頂邊已成功行駛；左側走廊因雷射周圍距離約 0.383 m，低於目前 0.40 m 安全門檻而停止，尚未繞完一圈，也未回到原出發點。導航程序已關閉。完整路段、停車位置、地圖門檻修正及下次檢查項目見 [測試報告](test_report_2026-12-15.md)。

## 導航改善與論文實驗工具

架構與證據見 [系統分析](docs/system_architecture.md)，量測及底盤人工測試見 [實驗程序](docs/experiment_protocol.md)，CSV／Bag 與分析指令見 [資料說明](experiments/README.md)。候選參數尚未證明改善實車表現。

```bash
ros2 launch u_corridor_nav2 native_nav2.launch.py \
  map:=/absolute/path/map.yaml \
  params_file:=/absolute/path/nav2_dwb_speed_matched.yaml \
  use_rviz:=true enable_motion:=false record_data:=true \
  output_dir:=/absolute/path/experiments
```

預設選 speed_matched 與無移動 Recovery；nav2_params.yaml 保留原設定。若要重現原始 Baseline，須同時指定 `params_file:=/absolute/path/nav2_baseline.yaml` 和 `bt_xml:=/absolute/path/navigate_with_recovery_baseline.xml`；原樹含 Spin，僅供比較，不代表可安全實車執行。完整實驗設定在 src/u_corridor_nav2/config：baseline 完全保留原參數；speed_matched 匹配 DWB 上限並使用無移動 Recovery；prediction 在速度匹配基礎上改 sim_time=3.0、vx_samples=10、vtheta_samples=21；alignment 在速度匹配基礎上改 PathAlign/GoalAlign=16/12、forward distance=0.3。enable_motion 預設 false。資料記錄可獨立 `ros2 run u_corridor_nav2 record_navigation_data --ros-args -p output_dir:=/absolute/path/experiments`。

使用者指定的 0.30 m/s 前進與 0.30 rad/s 旋轉候選設定須**同時**選擇 Nav2/Relay 與 Bridge 參數：

```bash
ros2 launch u_corridor_nav2 native_nav2.launch.py \
  params_file:=/path/to/native_nav2/src/u_corridor_nav2/config/nav2_dwb_030_candidate.yaml \
  bridge_params:=/path/to/native_nav2/src/u_corridor_nav2/config/bridge_030_candidate.yaml \
  use_rviz:=true enable_motion:=false
```

2026-12-16 短測確認 Relay 前進與旋轉命令上限都到達 0.30；前進有 odom 位移，旋轉仍沒有可辨識 odom 角度變化。這只是短脈衝測試；後續已在 RViz 設定當日初始姿態並執行分段導航。實測資料見 [12 月 16 日報告](test_report_2026-12-16.md)。

同日下午在操作者確認車可自行前進與自轉後，以 domain 43、RViz 初始姿態重試分段長方形。入口、底邊、右側、頂邊及左側中段成功；左側後半在約 `(12.88, 2.50)` 因 LiDAR 最近 0.385 m 觸發 0.40 m Relay 停止，未繞完或返回原起點。完整 Action、CSV 與分析結果見同一份報告。頂邊與左側入口曾因過早判讀單筆姿態取消任務，後續已改用連續位置與 Action 結果判斷。原先短測的旋轉結論不適用於所有情境：完整 Nav2 路線中 odom 確有轉向；低角速度命令與大角度轉向行為仍需另行分析。

Relay 診斷為 /velocity_relay/diagnostics 的 std_msgs/String JSON，5 Hz，包含前、左、右、後及全周距離、原命令、最終命令、逾時、速度限幅、倒車禁止、安全停止及停止原因。安全門檻仍為前方 0.65 m、周圍 0.40 m。原始 Spin 可能被安全門檻阻擋；候選流程已停用 Spin。Footprint 必須用實測尺寸產生另存設定，詳見實驗程序。

## 第一階段：無外部設備的軟體檢查

目前未連接光達或底盤時，**不要執行** `native_nav2.launch.py`；即使 `enable_motion:=false`，完整 Launch 仍會啟動 LiDAR 與 UART Bridge。純軟體檢查只執行下列命令，不發布任何 ROS 速度命令：

```bash
source /opt/ros/foxy/setup.bash
cd /path/to/native_nav2
python3 -m pytest -q tests
python3 -m compileall -q src/u_corridor_nav2 scripts tests
colcon build --symlink-install --packages-select u_corridor_nav2
colcon test --packages-select u_corridor_nav2
colcon test-result --verbose
```

四組參數的差異見 [實驗說明](experiments/README.md)；安全架構與軟體分析見 [系統架構](docs/system_architecture.md)。實車待驗證工作集中於 [待驗證清單](docs/hardware_validation_pending.md)。原始地圖、Baseline、實車報告及既有實驗資料保留。長期可將雷射、UART 與 URDF 統一收在 `robot_base` 工作區，SLAM 留在 `native_slam`，此套件只管理 Nav2、Relay 與實驗工具；遷移前以目前三個外部套件的 package 名稱及 topic/TF 介面為準。
