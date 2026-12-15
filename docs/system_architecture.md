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
- 行為樹恢復為清 costmap、Spin、Wait；Spin 可能受周圍門檻阻擋。BackUp 插件雖載入但樹未使用；relay 禁止倒車，直接呼叫 BackUp 會衝突。

## 舊實車報告確認

2026-12-15 右側估計最大偏移約 0.136 m；左側 0.383 m 量測使 relay 停止並造成進度失敗。舊圖 free_thresh 已修正為 0.19，修正後路徑檢查無穿越灰色未知區。報告沒有同步完整 bag，不能據此計算真實定位精度、角速度頻譜或證明 DWB 根因。

## 待驗證

輪胎滑移、馬達死區、左右輪差異、encoder 比例、接收延遲、AMCL 航向跳動、costmap 不對稱、DWB 計算時間及 relay 限幅各自的貢獻均需控制變因實驗。候選設定尚無實車性能結果。
