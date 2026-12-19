# 本機 Foxy：單目標直線測試

本階段未啟動實車。本文件的「啟動導航」與「送目標」須等操作者確認現場淨空、車況、起點及目標後才執行。固定 `nav2_dwb_030_straight_candidate.yaml` + `bridge_030_candidate.yaml`，不改參數、不跑巡邏、不直接發布 `/cmd_vel`。目前沒有可保證安全的地圖座標。

先固定同一組參數與同一路線重複三次。這次不用修改 `my_patrol.yaml`，以 RViz 單目標測試；拿到可重複的命令／回授／定位資料後，才依證據一次調整一項參數。

## 1. 環境與建置（不會啟動車輛）

以下四個 setup.bash 已核對在本機存在。每個終端先執行：

```bash
export P=/home/yu/ros2_ws/5floor_newproject/native_foxy/u-corridor-nav2
source "$P/scripts/source_native_foxy.bash"
cd "$P"
```

首次更新後建置一次，再重新載入環境：

```bash
colcon build --symlink-install --packages-select u_corridor_nav2
source "$P/scripts/source_native_foxy.bash"
```

環境為 Foxy、`rmw_fastrtps_cpp`、`ROS_LOCALHOST_ONLY=1`、`ROS_DOMAIN_ID=43`。確認沒有另一套 SLAM、導航、巡邏或遙控同時運作：

```bash
ros2 node list
ros2 topic info /cmd_vel --verbose
```

## 2. 現場確認後：每次建立新目錄並啟動導航／CSV

每次只做一個目標。三次測試重複本節到結束，每次新建 RUN，不能對既有目錄重錄。先確認電量、輪胎／載重、起點與車頭方向一致，確認直線上整段淨空；記錄不同之處。

終端 A：

```bash
export RUN="$P/experiments/straight_$(date +%Y%m%d_%H%M%S_%N)"
mkdir "$RUN"
printf '%s\n' "$RUN"
printf '起點/終點：待現場選定\n路線長度：\n電量：\n載重/輪胎/地面：\n影片檔名與同步偏差：\n' > "$RUN/operator_notes.txt"
ros2 launch u_corridor_nav2 native_nav2.launch.py \
  params_file:="$P/src/u_corridor_nav2/config/nav2_dwb_030_straight_candidate.yaml" \
  bridge_params:="$P/src/u_corridor_nav2/config/bridge_030_candidate.yaml" \
  enable_motion:=true use_rviz:=true record_data:=true output_dir:="$RUN"
```

`enable_motion:=true` 會啟用 Relay；導航目標一旦送出就可能移動。CSV 會存於 `$RUN/時間戳/events.csv`，並保存選取的 Nav2／Relay、Bridge、BT、地圖、載入的 Python 程式與版本資訊。

## 3. Bag、有效參數與初始定位

終端 B 先載入第 1 節環境，再把終端 A 印出的 RUN 路徑貼入：

```bash
read -r -p '貼上本次 RUN 完整路徑：' RUN
export RUN
python3 "$P/scripts/capture_runtime.py" "$RUN"
```

這支工具只查詢 ROS，不發布命令；保存 Nav2／Relay／Bridge 等**執行中的參數**、節點列表、topic QoS 與時間。若有 incomplete／缺少 publisher，先處理，不送目標。檔案快照不能代替有效參數，錄製中也不要修改參數。

Foxy 本機已確認支援 `--qos-profile-overrides-path`。預設配置：scan／odom／IMU／動態 TF 使用 best-effort、volatile 訂閱；`/tf_static`、AMCL、action status、rosout 使用 reliable、transient-local，以接收保留資料。QoS YAML 已通過本機 Foxy parser；**實體 publisher 的當次 QoS 仍須核對 runtime 下 qos_*.txt**。若實際不同，不要直接沿用不相容 QoS。best-effort 可以接 reliable publisher，但仍可能丟包。

```bash
ros2 bag record -o "$RUN/bag" \
  --qos-profile-overrides-path "$P/src/u_corridor_nav2/config/straight_bag_qos.yaml" \
  --include-hidden-topics \
  /tf /tf_static /x10/scan /rosout /imu/data_raw \
  /odom /amcl_pose /nav2_cmd_vel /cmd_vel /plan /local_plan \
  /velocity_relay/diagnostics /navigate_to_pose/_action/status \
  /local_costmap/costmap /global_costmap/costmap
```

Costmap 使用 rosbag 自動發現的 QoS；記錄開始後確認訂閱成功，磁碟空間足夠。CSV 的 scan_clearance 只是區域最短距離，**不是完整 scan**；舊 CSV 不包含 TF／rosout／costmap，也不能事後補回。

操作者在 RViz 使用 **2D Pose Estimate** 完成初始定位，確認地圖與雷射對齊、TF 正常，再選擇寬敞區約 3～5 m 的直線。依現場淨空縮短，不能將文件中的歷史位置當成安全目標。車頭先對準直線，目標箭頭也沿相同方向。

## 4. 單目標、影片與三次重複

**停在這一步等待使用者確認現場與目標位置。** 確認後由操作者在 RViz 用 **Nav2 Goal／2D Nav Goal** 送出一個目標；不要啟動 patrol_manager，也不要連點多個目標。

- 從送目標前就同步拍攝整台車、地面參考線與車頭方向。可讓另一支相機或同一畫面拍到電腦 `date +%s.%N`，送出前做可見同步動作，記錄相機／主機時差與估計誤差；影片未校時不能拿來推算毫秒延遲。
- 記錄起點、目標座標／方向、電量、地面、輪胎、載重、結果與影片檔名到 operator_notes.txt。
- 出現危險立即使用實體急停；取消後確認停止。失敗／取消保留資料，不把安全停車段納入直線分析。
- 完成單目標後先確認車已停，再 Ctrl+C 結束導航、bag。不要依靠終止記錄程式停車。
- 回到相同起點與方向後，再新建 RUN，重複共三次。回起點的過程不要混進下一個正式測試；測試參數保持一致。

## 5. 結束後檢查與分析

終端 B 結束 bag 後：

```bash
ros2 bag info "$RUN/bag"
CSV=$(find "$RUN" -maxdepth 2 -name events.csv -print -quit)
python3 "$P/scripts/analyze_straight_line.py" "$CSV" --list-tasks
python3 "$P/scripts/analyze_straight_line.py" "$CSV" --suggest-windows
```

`--suggest-windows` 只提出任務內最長的前進命令連續區間，頭尾各刪 2 秒，**不是自動證明直線有效**。對照影片／AMCL／有效計畫確認中段，排除起步、轉角、到點旋轉、取消、安全停止；必要時縮小時間窗。時間為 CSV receive_time 的 epoch 秒，不是影片秒數。較短路段可能沒有足夠有效中段，此時保留資料，不強行計算。

```bash
read -r -p '選取中段起始 receive_time：' START
read -r -p '選取中段結束 receive_time：' END
read -r -p '選取依據（影片/位置/排除哪些區段）：' REASON
python3 "$P/scripts/analyze_straight_line.py" "$CSV" \
  --start "$START" --end "$END" --reason "$REASON" \
  --switch-threshold 0.02 --output "$RUN/straight_analysis"
```

輸出 command_response.png、heading_changes.png、straight_error.png、metrics.json、逐事件 CSV 與 report_zh.md。輸出目錄存在時拒絕覆寫；重選時間窗用新目錄。每次採相同切換門檻與相同選取規則；比較長度／時間／每公尺切換、命令反向觀察、定位增量修正、橫向誤差及資料完整性。三次不足以保證任意場景穩定，但能先檢查可重複性。

純離線重現兩份歷史資料，不需要 ROS 或硬體：

```bash
python3 "$P/scripts/analyze_straight_history.py" \
  --output "$P/analysis/straight_recheck_$(date +%Y%m%d_%H%M%S_%N)"
```

## 分析邊界

所有命令以 recorder 接收時間畫圖，Twist 無來源時間。AMCL 與 odom 航向各自 unwrap；修正代理量使用來源時間向前配對（最多 75 ms），只比較航向**增量**，不相減不同 frame 的位置、不插值。路徑誤差只用 map AMCL 對該任務最近已收到的 map global plan；這不證明 DWB 在每次評分時使用的內部路徑完全相同。

沒有觀察到反應不等於死區，首次同方向 odom 的時間不等於馬達延遲。75 ms 配對誤差、底盤主機時間戳、閉迴路反向及影片誤差都須保留。若 bag 有缺少 TF/static、scan 或 QoS 警告，先補錄，不據不足資料更改 DWB。
