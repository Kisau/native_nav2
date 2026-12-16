# 系統架構與證據分級

```mermaid
flowchart LR
 L[X10 driver] -->|/x10/scan laser_link| A[AMCL]
 L --> C[Local costmap / DWB]
 M[Map server] --> A
 M --> G[Global static costmap / NavFn]
 B[UART bridge] -->|/odom + odom to base_link| A
 B --> C
 A -->|map to odom| G
 G -->|/plan| C
 C -->|/nav2_cmd_vel| R[Velocity relay]
 R -->|/cmd_vel| B
 R -->|diagnostics| D[CSV recorder]
```

## 程式碼確認

- Baseline DWB 0.12 m/s、0.15 rad/s，relay 0.10 m/s、0.12 rad/s。分別截斷兩軸可能改變 w/v 曲率；前方停止而保留轉向也會改變預測軌跡。安全限制優先，應先匹配 DWB 上限。
- DWB PathAlign/GoalAlign 權重 32/24、forward point 0.1 m；低速下高方向權重可能增加修正，但未證明為蛇行根因。Foxy 本機 one_d_velocity_iterator.hpp 在可達速度區間跨零時插入零；奇數取樣不保證任意非對稱加速度窗口一定含零，需檢查 iterator。
- 全域只有 static+inflation，未知區禁止；局部 obstacle+inflation。半徑 0.25、膨脹 0.45 m。較小 footprint 會低估角落掃掠，靠牆路徑與 relay 門檻可能不一致。全域缺少動態障礙層，局部負責即時避障，規劃一次的行為樹遇障礙可能持續等候直到恢復。
- URDF 輪半徑 0.072 m、輪中心左右距離 0.35 m、前後 0.31 m；車體盒 0.46×0.39 m。這些是模型值，Gazebo 插件並未控制實車 UART encoder。
- laser_joint xyz=(0,0,0.38)、rpy=(0,0,0)。X10 frame_id=laser_link，點雲額外變換關閉；需實測雷射正前方與外參。
- bridge 以底盤回傳 vx/wz、主機接收時間積分 odom，非 holonomic 時 vy=0；dt 超過 1s 不積分。沒有每輪 encoder 校正參數或每輪速度 topic，需 MCU/encoder 資料才能驗證左右輪。
- AMCL differential、update_min_d/a=0.05、500–2000 particles、likelihood_field。離散更新可能造成 map→odom 跳動，尚無航向時間序列證據。
- 原始行為樹恢復為清 costmap、Spin、Wait；Spin 可能受周圍門檻阻擋。原始 BackUp 插件雖載入但樹未使用；relay 禁止倒車，直接呼叫 BackUp 會衝突。原始 XML 已另存 `navigate_with_recovery_baseline.xml`。目前候選樹只清 costmap、Wait 2 秒、最多兩次恢復重試；候選 YAML 只載入 Wait。這避免發出已知不相容的移動恢復命令，但狹窄走廊中仍可能無路可走，須由任務失敗向操作者回報。

## 2026-12-15 純軟體修改後資料流

Nav2 DWB 與 recoveries_server 的速度命令透過 remap 到 `/nav2_cmd_vel`；Relay 在 `enable_motion:=true` 時才訂閱並送到 `/cmd_vel`，UART Bridge 訂閱 `/cmd_vel`。Relay 的 20 Hz 定時輸出是命令重複發布，並沒有加速度斜率限制；DWB 的 `acc_lim_x=0.25`、`decel_lim_x=-0.3`、`acc_lim_theta=0.3`、`decel_lim_theta=-0.4` 是預測限制，Relay 的緊急停車可直接將輸出設為零，故可能與 DWB 預測不同。此處安全停止優先，不以降低門檻換取進度。`/velocity_relay/diagnostics` 以 5 Hz JSON 記錄扇區距離、逾時、原始與輸出命令、速度限幅、倒車阻擋和安全停止原因。

四組完整設定均保留原始地圖與 AMCL。Baseline 是原始參數快照，包含舊恢復插件與較高 DWB 上限；其他三組統一 DWB 0.10 m/s、0.12 rad/s 並採用不移動的 Recovery。Prediction 額外改 `sim_time=3.0`、`vx_samples=10`、`vtheta_samples=21`；Alignment 額外改 PathAlign/GoalAlign 權重和 forward point。Foxy 的速度 iterator 在跨越零的取樣區間可插入零，仍需實際控制器樣本與 CPU 計時驗證 10 Hz。各候選的安全門檻仍為前方 0.65 m、周圍 0.40 m。

Goal Checker 的位置容差為 0.25 m；DWB 內部 `xy_goal_tolerance=0.15` m，停止判斷的數值不同，可能影響終點旋轉行為。Progress Checker 要求 35 秒內移動 0.1 m；Relay 因障礙持續停車會導致進度失敗。角速度振盪尚無同步實驗資料，不能歸因於單一 Critic、AMCL 或底盤。

目前 Local Costmap 使用 scan obstacle+inflation；Global Costmap 使用 static+inflation，不會將即時障礙加進全域規劃。候選 YAML 移除未列入 `plugins` 的 stale layer 區塊，兩張 Costmap 的半徑、inflation 0.45 m 和 cost scaling 3.0 保持原值。`footprint_padding` 未明示，需在量測後與本機 Foxy 有效參數一起核查。這些 Costmap 與 Relay 的全周最低距離判斷幾何上不同，狹窄通道可能 Nav2 規劃可過而 Relay 停車。

## 舊實車報告確認

2026-12-15 右側估計最大偏移約 0.136 m；左側 0.383 m 量測使 relay 停止並造成進度失敗。舊圖 free_thresh 已修正為 0.19，修正後路徑檢查無穿越灰色未知區。報告沒有同步完整 bag，不能據此計算真實定位精度、角速度頻譜或證明 DWB 根因。

## 待驗證

輪胎滑移、馬達死區、左右輪差異、encoder 比例、接收延遲、AMCL 航向跳動、costmap 不對稱、DWB 計算時間及 relay 限幅各自的貢獻均需控制變因實驗。候選設定尚無實車性能結果。
# 自動巡邏任務管理（2026-12-16）

`patrol_manager` 讀取獨立 YAML 路線，逐點呼叫 `/navigate_to_pose` Action，等待成功才送下一點；全部成功後返回 YAML 指定 `home`。它只發布 Action goal，不發布速度命令。啟動需要明確 `--arm`，且持續接收 `/amcl_pose` 及 `/velocity_relay/diagnostics`。失敗或持續安全停止時取消目標、停止整輪並寫入 JSONL。仍由 Nav2、Velocity Relay、UART Bridge 完成速度控制；完整操作見 [巡邏說明](patrol_manager.md)。
