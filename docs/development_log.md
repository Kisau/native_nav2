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

## 2026-12-15：第一階段純軟體安全與架構修正

目的：使速度安全決策可用純函式測試，移除與禁止倒車、全周安全停止衝突的候選 Recovery 動作，明確保存未驗證的硬體事項。

原始問題：Relay 的扇區計算、逾時、阻擋與診斷耦合；無有效雷射資料只以零值間接阻擋。原始行為樹會 Spin，恢復插件載入 BackUp，Relay 禁止負線速度。Costmap 半徑 0.25 m 與 URDF 車體盒角落約 0.30 m 不一致；候選設定中包含未被 plugins 使用的圖層區塊。

修改檔案：`velocity_relay.py`、`navigate_with_recovery.xml`、新增 `navigate_with_recovery_baseline.xml`、三組 `nav2_dwb_*.yaml`、`generate_footprint.py`、`record_navigation_data.py`、`analyze_navigation_data.py`、`package.xml`、`setup.py`、`tests/test_research_tools.py`、README、system_architecture、hardware_validation_pending、development_log。

修改前後參數：Baseline、`nav2_params.yaml`、地圖與 Relay 0.65/0.40 m 門檻、0.10/0.12 m/s(rad/s) 上限均保持。候選 BT 恢復重試 6→2、Wait 5→2 秒、移除 Spin；候選 YAML 的恢復插件由 spin/back_up/wait 改為 wait。DWB 三組速度、加速度、Critics 與 AMCL 未改動。兩張候選 Costmap 仍為 robot_radius 0.25 m、inflation 0.45 m、cost scaling 3.0，只刪掉未啟用圖層的殘留區塊。

技術原理：Relay 的 `scan_clearances` 將空白或無效雷射資料視為無安全證據，`decide_velocity` 對逾時、無效速度、多發布者與周圍障礙輸出零速度；前方障礙只禁止前進，保持原角速度策略。診斷分別標記 `safety_stopped`、`speed_limited`、`reverse_blocked`。恢復只清圖與等待後有限次重規劃，避免產生已知與 Relay 衝突的 BackUp/Spin 命令。Footprint 只能由人工量得的外廓產生另一個檔案，不能覆蓋輸入。

測試方法與實際結果：Python compileall 通過；5 個 YAML 無重複鍵且解析通過、兩個 BT XML 解析通過；mock 雷射、速度安全策略、Footprint 輸出、記錄器地圖快照及合成 CSV 共 11 項 pytest 通過。合成直線軌跡的 MAE/RMSE 均為 0.2 m、角速度符號切換 2 次、一次安全停止，皆為工具驗證值，非實車結果。Foxy colcon build 成功；`colcon test` 執行 1 個入口測試並呼叫同一組 11 項 pytest，通過；Launch `--show-args` 靜態解析正常。所有檢查均未啟動硬體或向 ROS topic 發布速度命令。

尚未完成的驗證與研究限制：實車尺寸、LiDAR 外參、底盤 odom/輪速、AMCL 航向、DWB 10 Hz、候選組效能、完整環形導航均待測；具體清單見 `hardware_validation_pending.md`。外部套件由現有工作區提供，沒有移動或修改驅動原始碼。

下一步：先量測車體與外參，再以獨立候選 Footprint 做靜態與低速驗證；固定條件採集 bag，對四組設定做多次比較，記錄失敗與安全停止。

## 2026-12-16：實車啟動與短距離控制檢查

目的：在操作者確認場地安全後，檢查光達、UART、Relay 與低速底盤響應。

原始問題與修改：`nav2_dwb_speed_matched.yaml` 中 `map_server.yaml_filename: ''` 使 Launch 傳入的地圖路徑失效；移除此空值。保留操作者已修改並確認的 0.46 × 0.39 m 長方形 Footprint。前方 0.65 m、全周 0.40 m 安全門檻及速度上限未改。

技術原理：Map Server 使用 Launch 的 `map` 路徑；運動命令經 Relay 安全檢查後由 UART Bridge 接收。測試方法、實際數據及研究限制見根目錄 `test_report_2026-12-16.md`。光達收到有效資料，UART 已連線；0.05 m/s 約 2 秒時 odom x 增加約 0.057 m；Relay 輸出 0.12 rad/s 旋轉命令時 odom 角速度仍為 0。這些 odom 數值是估計量，沒有獨立實體真值。

尚未驗證：車體外廓是否包含突出物、旋轉低速死區來源、里程計尺度、AMCL 初始姿態與 Nav2 完整導航。下一步先觀察輪子與 UART 回傳，再設定 RViz 初始姿態進行分段導航。

### 2026-12-16：0.30 速度候選與短測

目的：依操作者要求，建立前進 0.30 m/s、旋轉 0.30 rad/s 的一致速度上限，同時驗證較高命令能否通過 Relay 與底盤介面。

修改前後：原速度匹配組 DWB/Relay 為 0.10 m/s、0.12 rad/s，Bridge 旋轉上限為 0.20 rad/s。新增完整 `nav2_dwb_030_candidate.yaml` 和 `bridge_030_candidate.yaml`，三者候選上限為 0.30 m/s、0.30 rad/s；Launch 增加 `bridge_params` 選項。原始與速度匹配設定、地圖、Footprint 及 0.65/0.40 m 安全門檻未改。

原理：三層速度上限須一致，避免上游預測與下游限幅不符。獨立候選檔方便控制變因與回退。測試方法及結果見 `test_report_2026-12-16.md`：靜態 Python/YAML 測試、11 項 pytest 和 colcon build 通過；Relay 旋轉輸出達 0.30 rad/s，但 odom 角速度接近零；前進輸出達 0.30 m/s、odom 估計位移約 0.191 m。這些不是實體真值量測。

研究限制與下一步：尚需觀察車輪、檢查 MCU 對旋轉命令的回應及電池負載狀態；AMCL 初始姿態與完整 Nav2 路線未測。先解決轉向再做地圖導航比較。

### 2026-12-16：長方形路線分段測試與分析修正

目的：在操作者確認場地安全、人工標定 AMCL 後，以 0.30 候選組重試昨天長方形。原始問題為長直線左右修正及左側走廊安全停車。參數保持 0.30 m/s、0.30 rad/s 候選上限與 0.65/0.40 m 安全門檻；沒有修改地圖或 Footprint。

修改檔案：`scripts/analyze_navigation_data.py`、`tests/test_research_tools.py`、`test_report_2026-12-16.md`、本紀錄。技術原理：Relay 診斷在未收到有效 Nav2 命令時以 JSON null 表示原速度，分析工具計算停止次數時應將 null 視為零，避免 `abs(None)` 例外；加入合成 null 診斷回歸測試。

測試方法與結果：Foxy domain 43、RViz 人工初始姿態、NavFn 規劃成功後逐段 NavigateToPose；6 段成功、3 段人工取消。頂邊取消一次源於過早依單筆姿態判斷卡住，續跑後成功。左側中段成功通過昨天停車區；最後在 map 約 `(12.88, 2.50)` 處 LiDAR 最近 0.385 m，低於 0.40 m，全速命令被 Relay 歸零，任務取消並關閉節點。CSV 離線分析成功，11 項 pytest 通過。完整時間、各段結果與估計軌跡指標見 `test_report_2026-12-16.md`。

研究限制與下一步：未完成整圈；需要人工量測停車處牆面淨空、LiDAR 到車體外參與車體突出物，並比較局部 Costmap、Footprint 與 Relay 判斷。底邊角速度正負切換 22 次，但不能推斷唯一成因；AMCL/odom 均為估計值，沒有獨立真值。下一步在量測與更新安全幾何後重試左下角及回起點。

### 2026-12-16：補齊實際操作報告

目的：讓操作者能重現本日使用的 Foxy 本機啟動、AMCL 初始定位、Nav2 分段導航、Relay 診斷、取消目標及關閉流程。新增 `docs/operation_report_2026-12-16.md`，並在 README 加入入口；程式與安全參數未修改。報告依本日 Action、CSV 和已驗證的 Launch 參數撰寫，說明 Nav2 自行產生速度而操作者只送分段目標。限制：路線座標依本日地圖與起點而定；左側 0.385 m 停車仍未解決，不能直接重播整圈。下一步先量測左側淨空與車體外廓，再以新實驗確認可通行性。
