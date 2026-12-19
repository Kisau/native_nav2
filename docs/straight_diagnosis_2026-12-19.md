# 直線搖擺：先核對命令與底盤反應

已完成兩份歷史 CSV 的離線分析，未啟動實車移動，也未修改 DWB／Bridge 或 Relay 安全參數。主要發現是：命令反向後，odom 多次仍短暫回報原方向角速度；尚不能斷定是馬達延遲、死區或 DWB 調校問題。下一步固定目前 straight candidate 與 bridge candidate，在現場確認的寬敞直線做三次單目標測試及同步錄影。

## 範圍與重現

只讀兩次實驗各自保存的 `params_file.yaml`，沒有將現在 YAML 當成歷史有效參數。快照僅有四項差異：PathAlign.scale 32→16、GoalAlign.scale 24→12，兩者 forward_point_distance 0.1→0.3。歷史 Bridge 設定、執行中參數與當時原始碼版本未保存，不能事後確認。

兩段都選 AMCL map x=15～23 m、y=-0.5～1.5 m 的連續中段，以該區首末 AMCL **接收時間**界定封閉窗口。所有 topic 使用同一窗口，不使用整圈統計：

| 指標 | 131856 原候選 | 165604 直線候選 |
|---|---:|---:|
| 起始 receive_time | 1797398512.1337867 | 1797411524.8089886 |
| 結束 receive_time | 1797398539.1876578 | 1797411551.8113563 |
| 持續時間 | 27.054 s | 27.002 s |
| odom 估計長度 | 8.056 m | 8.040 m |
| Nav2／Relay 方向切換 | 9／9 | 13／13 |
| Nav2 每公尺切換 | 1.117 | 1.617 |
| Nav2 angular.z 標準差 | 0.2021 rad/s | 0.1628 rad/s |
| AMCL 對有效計畫橫向 RMSE | 0.0591 m | 0.0864 m |

切換排除 |w|≤0.02 rad/s；可用 --switch-threshold 調整，但比較時須一致。窗口嚴格位於各自成功任務的開始／結束之間，Nav2 v 維持 0.3 m/s，沒有起步／到點旋轉、取消或已記錄的安全停止／限幅。局部計畫切線跨度分別約 0.00043／0.00275 rad，排除轉角。五種主要資料在窗口內皆沒有超過 0.3 秒的接收缺口。

早先報告若使用「每筆命令對最近 AMCL 的位置篩選」，端點會多出少數命令，因此可能得到 10 次而不是本次 9 次；本次明確保存時間窗，避免混用。兩次不是完整受控實驗，不能用 RMSE 差異單獨證明參數改善或惡化。

重現指令（輸出目錄須不存在）：

```bash
python3 scripts/analyze_straight_history.py --output analysis/new_straight_review
```

本次結果位於 [analysis/straight_20261219](../analysis/straight_20261219/)，每組包含命令／回授、航向、誤差三張圖、metrics.json、逐次觀察表與中文報告。comparison.json 保存快照差異；metrics 保存 CSV、快照與分析程式雜湊。

## 命令與反應

Relay 同筆 diagnostic 的 raw/output 線／角速度，在兩段分別 117／109 筆中均一致，沒有記錄到安全停止或限幅；Nav2 與 Relay 反向次數也一致。這支持先往 Relay 之前的決策與之後的底盤反應查，而不是先修改 Relay。診斷約 5 Hz，不能保證沒有漏掉更短暫的事件。

Relay 反向後，到首次同方向 odom 回授之前，原候選 7/9 次、直線候選 9/13 次曾觀察到舊方向旋轉。個別事件可見數百毫秒後才回報同向；但下一次反向、已有的動量、命令幅度改變與一秒觀察上限，都會影響這個時間，不能把它當作已辨識的馬達延遲。工具保留逐次資料與截尾標記，不輸出強行估計的單一延遲。

小角速度附近同時出現接近零、仍維持舊方向或已有同向的 odom 樣本。另將固定小命令持續至少 0.3 秒的段落列出，略過前 0.2 秒作探索性比較；這個略過值不代表底盤真的已穩定。資料不支持宣布某個固定死區值。先用三次直線影片確認車身實際反應是否與 odom 一致，再決定是否需要另外設計底盤動態測試。

目前 Bridge 程式以底盤回報角速度積分 yaw，odom header stamp 是主機處理 UART 回授時產生，沒有 MCU 採樣時間或命令實際送達時間。odom 航向與 odom 角速度不構成兩份獨立真值；且不能保證歷史實驗使用的 Bridge 與目前版本完全相同。

## AMCL 是否先觸發修正

以 AMCL 來源時間向前找不超過 75 ms 的 odom，兩段 117／115 筆皆可配對；只比較相鄰航向增量差，沒有相減不同 frame 的位置。±π 跨界用 wrap/unwrap 處理，不插值。

AMCL−odom 航向增量差絕對值中位數約 0.00343／0.00386 rad，最大約 0.01643／0.01517 rad。預設 0.02 rad 的較大修正事件門檻下沒有事件；因此沒有明確的「大幅 AMCL 航向修正先發生」證據，但這不排除較小修正、橫向位置修正、TF 時序或 costmap 對控制器的影響。

AMCL source→receive 最大約 64／71 ms，odom 約 25／32 ms；不同 topic 接收先後不是控制器採樣先後。heading_increment_residuals.csv 保存來源區間、配對誤差及最近命令切換相對接收時間，僅供觀察時序，不推斷因果。沒有歷史 TF、完整 scan、costmap 或 DWB 實際決策輸入，無法證明 AMCL 觸發了特定一次反向。

## 已補的工具與下一步

- 延用原 CSV schema，補存 Bridge／BT、來源設定是否存在、載入的 Python 程式、Git 狀態／差異、ROS 套件版本、環境，以及 odom child_frame／covariance。
- capture_runtime.py 另存當次有效 Nav2／Relay／Bridge 等參數與 topic QoS，只有查詢，不發布目標或速度。
- 提供 Foxy rosbag QoS YAML 與 TF/static、scan、rosout、IMU、命令、任務、plan、costmap 記錄指令。CSV 不假裝包含這些完整原始訊息。
- 分析器要求任務內明確時間窗，拒絕含停止／限幅／轉角或錯誤 frame 的窗口；缺口只報告不插值，odom 缺口時不輸出每公尺比率，所有輸出拒絕覆寫。

先依 [單目標測試流程](straight_test_protocol.md) 做同一路線、同一組參數三次，暫時不改 my_patrol.yaml。由操作者完成初始定位、確認 3～5 m 現場淨空並送一個目標，記錄同步影片。三次之後再依證據決定候選修改，一次只改一項；此階段沒有新增猜測的導航候選設定。

## 驗證與限制

完成 Foxy colcon 建置、離線回歸測試、ROS_DOMAIN_ID=143 隔離 Recorder 初始化／快照檢查、Foxy QoS parser 檢查與 launch --show-args。隔離測試沒有啟動底盤或發布速度。建置只有既有 mecanum_controller overlay 重複警告，目標套件建置成功。

Domain 43 的只讀節點查詢當時沒有列出節點，故尚未驗證下一次實體 publisher QoS 或 bag 收錄完整性。測試前以 capture_runtime 與 bag info 核對；這不是已完成的實車驗證。既有未提交的 experiments/README.md 與 12/18 報告修改保留，原始實驗 CSV／參數快照與導航基準設定均未覆寫。
