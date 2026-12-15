# 開發紀錄

## 2026-12-15：導航控制變因與實驗工具

目的：釐清蛇行來源，建立可比較、可記錄的 Foxy 實驗流程。

修改前：DWB max_vel_x/max_speed_xy=0.12、max_vel_theta=0.15；relay=0.10/0.12。半徑0.25，URDF 外框角落約0.30；左側0.383 m安全停止。沒有同步完整實驗數據。

修改檔案：config/nav2_baseline.yaml、nav2_dwb_speed_matched.yaml、nav2_dwb_prediction.yaml、nav2_dwb_alignment.yaml；launch/native_nav2.launch.py；velocity_relay.py；record_navigation_data.py；setup.py/package.xml；scripts/record_navigation_data.py、analyze_navigation_data.py、generate_footprint.py；tests/test_research_tools.py；README、docs、experiments/README。

參數：baseline原樣保留。速度組0.10/0.10/0.12；預測組在速度組基礎加sim_time=3、vx_samples=10、vtheta_samples=21；方向組在速度組基礎改PathAlign=16、GoalAlign=12、forward distance=0.3。其餘安全門檻、AMCL、地圖及原nav2_params不變。預設launch選速度組，enable_motion=false。

原理：先消除控制器與relay的正常速度上限差異，再單獨比較預測與權重；relay只新增診斷觀測。事件CSV保存原時間與座標系；分析採AMCL到同時刻最近全域線段的估計追蹤距離，不宣稱真實定位精度。外框產生器只讀人工尺寸，輸出另存完整設定。

測試實際結果：aarch64 Jetson本機Foxy可用；Python compileall通過，套件所有YAML解析通過；pytest 5項通過（限幅、前方/周圍停止、三類timeout、多發布者、禁止倒車、非有限命令、scan sector、diagnostic、參數保留、線段誤差）。colcon build成功，既有mecanum_controller overlay重複提示仍在。launch --show-args成功解析六選項且enable_motion=false。本機Foxy C++ iterator在對稱可達區間10/21取樣均有零角速度。

記錄器測試：隔離domain97，只啟動記錄器與合成發布者，CSV含odom、AMCL、path、nav/relay命令與diagnostic；另測任務執行/成功狀態。合成軌跡固定距直線0.2 m，分析MAE=0.2、RMSE約0.2；成功率無任務時null。合成數值只驗證工具，非實車成果。測試產物位於/tmp/nav_research_synthetic，圖表與metrics.json在各輪analysis資料夾。

未驗證：實車10 Hz、CPU負載、路徑/航向振盪改善、安全旋轉掃掠、底盤尺度、輪速、外框、真值定位。Local path實際topic與QoS應在現場確認。完整action result payload尚以任務客戶端補充，CSV使用action status終止狀態。CSV不同topic為非同步事件，未做時鐘偏差校正；分析誤差是估計量，AMCL跳動與odom滑移可能混入。

下一步：人工量測外框與雷射外參，寬闊場地底盤零角速度與轉向標定；固定條件每組至少5次短直線，量測控制週期及修正次數，再擴至長走廊/轉角/環形。這次沒有啟動實車移動、沒有安裝升級ROS套件、沒有commit/push。
