# 可重複實驗程序

先人工確認場地、急停與看守者。所有運動由使用者手動開始，本次開發不執行。每組至少重複 5 次，同地圖、起始姿態、路線、地面、電量、負載、footprint 與安全門檻；每輪重啟，記錄設定檔與實測環境。未修正 footprint 前先在寬闊區短距離驗證。

## 底盤校正

停用 Nav2 controller/recoveries，僅保留感測器、bridge、relay 和記錄器。確認 /cmd_vel 只有 relay。手動向 /nav2_cmd_vel 輸入有時間上限的測試命令，結束必須送零並確認 odom 停止；命令中止時 watchdog 仍生效。不可繞過 relay 直接長時間發布 /cmd_vel。

在地面標記起始中心線與朝向，先 0.03 m/s、angular.z=0、2 秒；看守者用 Ctrl+C 停止，再送零。逐級 0.05、0.08、0.10 m/s，各重複三次。記錄實際橫向偏移、量尺距離和 odom 距離；觀察命令已有但未移動的死區。每級重新擺正。例：確認安全後人工執行 `timeout -s INT 2 ros2 topic pub -r 20 /nav2_cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.03}, angular: {z: 0.0}}'`，隨即 `ros2 topic pub --once /nav2_cmd_vel geometry_msgs/msg/Twist '{}'`（若 CLI 不支援 --once，使用 -1）。

轉向先 linear.x=0、angular.z=±0.05 rad/s、2 秒；有完整旋轉掃掠淨空才逐級 0.08/0.12，使用地面角度標記、外部相機或角度儀比較 odom yaw。四輪差速地面滑移會影響角度，不可用 URDF 輪距當校正結果。左右輪一致性需 MCU 每輪 encoder/速度記錄；目前 bridge 只有車體速度，無法單獨證實。

## 尺寸量測與 footprint

相對 base_link 原點量測前、後、左、右最大外廓（包含輪胎、線材、突出支架）；量測雷射 xyz/rpy、輪胎有效半徑、左右輪中心距、前後距、煞停距離、感測器誤差與旋轉掃掠。使用 `scripts/generate_footprint.py --params INPUT --output NEW --front F --rear B --left L --right R` 產生獨立完整設定，再用 params_file 選取。F/B/L/R 必須是人工實測公尺；工具不提供猜測尺寸、不自動套用。先在 RViz 核對外框及 costmap。

## 導航對照

baseline 對照 speed_matched；prediction 與 alignment 分別只在 speed_matched 基礎上改預測取樣或方向權重，避免兩者同時改動。先 2 m 直線，再長走廊，再 90°，最後環形。安全停止要保留為失敗事件。

以 bag /nav2_cmd_vel 時間間隔檢查約 10 Hz，留意 /rosout 的 missed control rate；靜止時無法評估 DWB 運算頻率。記錄 CPU、p95/p99 控制間隔與超過 0.1 秒次數。預測組候選由 5×10 增至 10×21，sim_time 1.7→3.0，運算成本可能顯著增加。

CSV AMCL 距離至同時刻最新 map 路徑的誤差是估計追蹤誤差。Odometry 是 odom frame，不能直接與 map 路徑比較。真實定位精度需要獨立外部量測與時間、座標標定。部分任務沒有終止狀態時不得當成功；記錄器須在送目標前啟動。
