# 自動巡邏管理：ROS 2 Foxy 本機操作

`patrol_manager` 逐點送出 `NavigateToPose` Action。它不向底盤發布速度；Nav2 的速度仍走 `/nav2_cmd_vel → velocity_relay → /cmd_vel → UART Bridge`。每點須收到成功結果，才會送下一點；全部成功後送出 YAML 指定的 `home` 返回起點。導航失敗、目標逾時、安全停止持續超過指定秒數時會取消當前目標並停止整次巡邏。結果與耗時寫入 JSONL，每一行都是一筆事件。

## 先準備路線

複製 `src/u_corridor_nav2/config/patrol_route.example.yaml` 到自己的檔案，填入目前地圖 `map` 座標（公尺）與車頭角度 `yaw`（弧度，逆時針為正）。`home` 是**人工指定的返回位置**，不會在啟動時自動取車子當前位置。點名不可重複，數值須有限，至少要有一個 waypoint，`return_home` 必須是 `true`。

```yaml
frame_id: map
return_home: true
home: {name: start, x: 6.0, y: 0.0, yaw: 0.0}
waypoints:
  - {name: first_checkpoint, x: 8.0, y: 0.0, yaw: 0.0}
```

上面座標僅示範格式，**不是已驗證可行駛路線**。請先在 RViz 確認每一段地圖通行區、起點方向、車體外廓與 LiDAR 淨距。2026-12-16 左側走廊在 map 約 `(12.88, 2.50)` 發生 0.385 m 安全停止，未完成環線；在量測及修正前不要將該段納入自動巡邏。程式目前不檢查 YAML 點位是否落在牆內，是否可通行由 Nav2 規劃和現場安全檢查決定。

## 指令

每個終端機都載入相同的 Foxy、外部工作區及本專案 `install/setup.bash`，並設定相同的 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY=1`。先建置：

```bash
cd /home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2
colcon build --symlink-install --packages-select u_corridor_nav2
source install/setup.bash
ros2 run u_corridor_nav2 patrol_manager --route /absolute/path/my_patrol.yaml --check
```

終端機 A：在安全場地，確認硬體、急停和路線後啟動實車模式。以下是 2026-12-16 的 0.30 速度候選組，安全距離仍為前方 0.65 m、全周 0.40 m。這不是左側窄道通行的驗證結果。

```bash
ros2 launch u_corridor_nav2 native_nav2.launch.py \
  params_file:=/home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2/src/u_corridor_nav2/config/nav2_dwb_030_candidate.yaml \
  bridge_params:=/home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2/src/u_corridor_nav2/config/bridge_030_candidate.yaml \
  use_rviz:=true enable_motion:=true record_data:=true
```

在 RViz 用 **2D Pose Estimate** 標出實際位置與車頭方向，等待 Nav2 active、`map → base_link` TF、雷射點與地圖相符。確認 `/velocity_relay/diagnostics`、`/amcl_pose` 持續更新後，終端機 B：

```bash
ros2 run u_corridor_nav2 patrol_manager --route /absolute/path/my_patrol.yaml \
  --arm --output /absolute/path/patrol_runs.jsonl
```

`--arm` 是第二道啟動條件。若沒有 `--arm`，程式拒絕送目標；即使有 `--arm`，啟動前若 AMCL 或 Relay 診斷超過 2 秒沒有更新、Relay 偵測感測器逾時／周圍障礙／多個 `/cmd_vel` Publisher，仍不送目標。巡邏中同類問題持續預設 5 秒，會取消當前 Action 並通知終端機操作者。每段目標預設最長 600 秒；可用 `--goal-timeout` 與 `--safety-timeout` 指定秒數。`Ctrl+C` 會要求取消當前目標；仍須在車旁監看並能使用實體急停。

紀錄中的 `goal_start`、`goal_end` 含點名、Action 狀態與耗時；`patrol_end` 含總耗時、成功點數與**該次**目標成功率。`safety_stopped` 表示 Relay 診斷阻擋持續達門檻。若中途失敗，**不會嘗試自動返回起點**，因為失敗或安全阻擋時繼續送返航目標可能不安全。先處理原因，再從安全位置重新啟動。記錄器 `record_data:=true` 可另存每次導航的 ROS 事件 CSV；JSONL 保存任務管理結果。

## 尚待實車驗證

本功能只完成靜態、單元與編譯測試，尚未以實車巡邏。下一步先在寬敞區用一個短 waypoint 測試導航成功與返航，再刻意用軟體隔離環境測試取消、逾時和安全通知；最後在現場量測確認窄道通行與車體外廓。不要把範例座標或當日未完成的環線當成已驗證路線。
