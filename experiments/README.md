# 實驗資料

三份 CSV、兩次巡邏紀錄及下一步修改順序，見 [2026-12-18 實驗審查](../docs/experiment_review_2026-12-18.md)。其中區分導航 session、目標成功比例及整圈完成，並重新計算任務期間的命令頻率。

2026-12-16 的 `nav2_dwb_030_straight_candidate.yaml` 是在原 0.30 速度候選檔上只調整 PathAlign、GoalAlign 權重與前視距離的直線實驗組；差異及控制變因見 [直線分析](../docs/straight_line_analysis_2026-12-16.md)。後續 `20261216_165604_706439` 已保存該組的實車資料；單次比較尚未證明追蹤表現改善，詳見上述審查。

record_data:=true 時每輪建立獨立時間戳目錄，包含 events.csv、metadata.json、選取的完整參數、地圖 YAML 與其相對路徑引用的影像檔。資料為事件格式，data 欄是 JSON：odom/amcl pose、global_path/local_path 點列、nav_cmd/relay_cmd、diagnostic、task_status。每筆保留接收 ROS 時間、來源時間和 frame。Twist 沒有來源 stamp，僅有接收時間。Local path 若未發布則沒有該事件。

先 `ros2 topic list -t` 核對 /plan、/local_plan；控制器未發布 local path 時要記錄此限制。task_status 保存 UUID、狀態與開始/結束觀測時間；狀態 4=成功、5=取消、6=失敗。CSV 是狀態結果觀測，完整 action result 應以任務客戶端或 bag 的 action 服務記錄補充。

ROS Bag（在同一 Foxy/domain、送目標前啟動）：

```bash
ros2 bag record -o experiments/run_bag /odom /amcl_pose /plan /local_plan /nav2_cmd_vel /cmd_vel /x10/scan /tf /tf_static /velocity_relay/diagnostics /navigate_to_pose/_action/status /rosout
```

確認 bag 的 QoS 對 transient-local /tf_static 的接收；重播感測器時應隔離 domain 並關閉實車 bridge/relay。分析：`python3 scripts/analyze_navigation_data.py experiments/RUN/events.csv`。多個 CSV 同時輸入會產生 experiment_comparison.png。輸出包含 AMCL 地圖座標軌跡、獨立 odom 座標軌跡、追蹤誤差、線/角速度與命令比較、距離圖、metrics.json。沒有有效資料的指標為 null。成功率只針對已觀測終止任務，未終止數另列；估計距離來自 odom。

CSV 含感測器接收時間差，分析尚未做插值或獨立真值校正。angular 方向切換排除 |w|≤0.01 rad/s。安全停止次數是有非零請求時診斷阻擋狀態的進入次數，含 timeout/publisher 衝突；不同原因連續阻擋視為同一次。不要以此代替實體碰撞偵測。
