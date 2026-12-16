# native_nav2 本機操作與實車測試流程

日期：2026-12-16。平台：Jetson AGX Xavier、Ubuntu 20.04、ROS 2 Foxy，本機原生執行。本文記錄本日實際啟動與控制方式；地圖、車體及數據以本專案現有版本為準。

## 一、控制方式

我只在每段開始時送一次 `NavigateToPose` **目標位置與車頭朝向**。Nav2 用靜態地圖和 NavFn 規劃全域路徑；AMCL 結合 LiDAR 與里程計估計車在地圖上的位置；DWB 持續計算前進與轉向速度。Nav2 速度先到 `/nav2_cmd_vel`，Velocity Relay 檢查 LiDAR、里程計、逾時與距離門檻後，才送 `/cmd_vel` 給 WheelTec UART Bridge。這些速度命令是 Nav2 自動連續產生，不是我逐筆手動遙控。

```text
地圖 → Map Server → NavFn 規劃 → DWB 控制 → /nav2_cmd_vel
LiDAR + odom → AMCL 定位 ────────────────┘
/nav2_cmd_vel + LiDAR + odom → Velocity Relay → /cmd_vel → UART Bridge → 車輪
```

直接對 `/cmd_vel` 發 Twist 會繞過 Relay，僅供**單獨啟動 Bridge 的底盤診斷**。正常地圖導航使用 `NavigateToPose`；若要人工測試 Relay，命令送 `/nav2_cmd_vel`。

## 二、啟動前確認

1. 確認場地、車旁看守人員、急停與預定路線；確認 `/dev/ttyACM0`、`eth1` 與 LiDAR 網路可用。
2. 確認沒有另一份 Bridge、LiDAR Driver、Relay 或舊 Nav2 Launch 仍在執行；同一 UART 裝置只能由一個 Bridge 連線。本文的完整 Launch 會自行啟動 Bridge。
3. 每個終端機使用同一套 Foxy overlay 和同一 ROS domain。今天 domain 42 的 Action Client 曾連不上 Planner，整套重啟至 domain 43 後可正常執行。**不同 domain 的節點彼此看不到。**

```bash
source /opt/ros/foxy/setup.bash
source /home/yu/robot_ws/install/setup.bash
source /home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-slam/install/setup.bash
source /home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=43
```

本機建置指令；修改程式或設定後再執行：

```bash
cd /home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2
colcon build --symlink-install --packages-select u_corridor_nav2
```

## 三、啟動今天使用的完整導航

在**終端機 A**載入上面的四個 `setup.bash` 與三個環境變數，然後執行：

```bash
ros2 launch u_corridor_nav2 native_nav2.launch.py \
  use_rviz:=true enable_motion:=true start_bridge:=true record_data:=true \
  params_file:=/home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2/src/u_corridor_nav2/config/nav2_dwb_030_candidate.yaml \
  bridge_params:=/home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2/src/u_corridor_nav2/config/bridge_030_candidate.yaml \
  output_dir:=/home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2/experiments
```

這個 Launch 會啟動 X10 Driver、UART Bridge、Robot State Publisher、地圖、AMCL、Nav2、Velocity Relay、RViz 與 CSV 記錄器。`enable_motion:=true` 允許 Relay 把 Nav2 的命令送到底盤；預設值 `false` 不會讓 Nav2 目標驅動車子。`start_bridge:=false` 只在**已另行啟動同 domain 的 Bridge** 時使用，避免兩個 Bridge 搶 UART。

今天的候選設定讓 DWB 的最大前進 0.30 m/s、最大旋轉 0.30 rad/s 與 Relay 一致；Bridge 候選旋轉上限也為 0.30 rad/s。Relay 的前方 0.65 m、全周 0.40 m 停止門檻維持原值。Footprint 是操作者確認的 0.46 × 0.39 m 長方形，設定檔只描述以 `base_link` 為中心的盒體；輪胎、支架等突出物仍需核對。

## 四、在 RViz 建立當次定位

等待地圖出現，在 RViz 點 **2D Pose Estimate**，於車子實際所在的地圖位置按住滑鼠，朝車頭方向拖出箭頭後放開。每次重啟整套 Launch，尤其換 ROS domain，都要重新標定。AMCL 接受初始姿態後才會建立 `map → odom`；在這之前 Planner 等待 `map` TF 是正常現象。

在**終端機 B**載入相同環境，可檢查：

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 action list -t
ros2 topic info /cmd_vel
```

`tf2_echo` 應持續列出位置；`/cmd_vel` 在 Relay 啟動時應只有一個發布者。今天人工標定後，起點約為 map `(6.145, 0.165)`、朝地圖 +x。若 RViz 的 Navigation 面板顯示 Localization inactive，但 AMCL 節點 active 且 `map → base_link` 可查，應以 TF 與 AMCL 狀態為準。

## 五、我如何送分段導航目標

我先用 `ComputePathToPose` **只規劃、不移動**，確認 Action 回報 `SUCCEEDED`，再送同一目標給 `NavigateToPose`。例如第一段到 `(11.81, 0.35)`、朝東；在終端機 B 執行：

```bash
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 11.81, y: 0.35}, orientation: {w: 1.0}}}, planner_id: GridBased}'

ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 11.81, y: 0.35}, orientation: {w: 1.0}}}}'
```

第二個命令會等待 Action 結果。看到 `Goal finished with status: SUCCEEDED`，再送下一段。下表為今天使用的目標；方向四元數只列 `z, w`，其餘分量為零。

| 順序 | 位置 `(x, y)` m | 車頭方向 | `z, w` | 今日結果 |
| --- | --- | --- | --- | --- |
| 1 | `(11.81, 0.35)` | 東 | `0, 1` | 成功 |
| 2 | `(25.31, 0.60)` | 東 | `0, 1` | 成功 |
| 3 | `(25.31, 3.00)` | 北 | `0.7071068, 0.7071068` | 成功 |
| 4 | `(25.31, 18.35)` | 北 | `0.7071068, 0.7071068` | 成功 |
| 5 | `(11.81, 18.10)` | 西 | `1, 0` | 第一次人工取消，從當前位置續跑後成功 |
| 6 | `(11.81, 16.50)` | 南 | `-0.7071068, 0.7071068` | 短探測在入口原地轉向，人工取消 |
| 7 | `(11.81, 12.00)` | 南 | `-0.7071068, 0.7071068` | 成功 |
| 8 | `(11.81, 0.35)` | 南 | `-0.7071068, 0.7071068` | 接近左下角時安全停車，人工取消 |
| 9 | `(5.78, 0.04)` | 依現場方向 | 需重新選 | **未執行** |

這些是今天的**測試路線紀錄**，不是不經檢查就能重播的固定腳本。起始姿態、走廊障礙和停車位置會變；每段送出前應確認當前位置、路徑及 LiDAR 淨距。尤其第 6 段短目標造成較長原地轉向，不建議直接重播。完整結果見 `test_report_2026-12-16.md`。

## 六、監看、取消及關閉

可在另一個載入相同環境的終端機查看 Relay 診斷與速度：

```bash
ros2 topic echo /velocity_relay/diagnostics std_msgs/msg/String
ros2 topic echo /nav2_cmd_vel geometry_msgs/msg/Twist
ros2 topic echo /cmd_vel geometry_msgs/msg/Twist
```

`/nav2_cmd_vel` 是 Nav2 原始命令，`/cmd_vel` 是 Relay 實際放行的命令。Relay 若偵測到前方距離不足 0.65 m，會停止前進；全周最近距離低於 0.40 m 時，前進和旋轉都停止。感測資料或 Nav2 命令逾時也會輸出零速度。今天最後在 map 約 `(12.88, 2.50)` 量到 **0.385 m**，Relay 自動輸出 `(0,0)`；因此沒有完成整圈，也沒有返回起點。

若導航目標卡住，先在同 domain 的終端機取消所有進行中的 `NavigateToPose` 目標：

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal \
  '{goal_info: {}}'
```

確認 Action 回報 `CANCELED`、`/cmd_vel` 為零、`/odom` 速度為零。接著在終端機 A 按 **Ctrl+C** 關閉 Launch；若 Bridge 是另開的，也要關閉其終端機。不要在仍有導航目標執行時另用 `/cmd_vel` 手動控制。

## 七、資料與本次結果

`record_data:=true` 會在 `experiments/` 建立時間戳目錄，保存 `events.csv`、選用的參數及地圖快照。今天完整 Nav2 測試資料在 `experiments/20261216_131856_318504/`；分析圖和 `metrics.json` 在其 `analysis/`。重做離線分析：

```bash
python3 scripts/analyze_navigation_data.py \
  experiments/20261216_131856_318504/events.csv
```

今天 9 個已終止的目標中 6 個成功、3 個由我人工取消。底邊直線 820 筆 Nav2 角速度命令中，排除接近零的雜訊後有 22 次正負切換，和現場觀察的左右修正一致。整輪 AMCL 到所記錄路徑的估計追蹤 MAE 約 0.059 m、RMSE 約 0.078 m；這是**估計軌跡相對規劃路徑**，不是獨立量測的真實定位精度。本次未繞完的直接原因是左側最後一次 LiDAR 0.385 m 安全停車。詳情見根目錄 `test_report_2026-12-16.md`。
