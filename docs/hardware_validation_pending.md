# 待實車驗證項目

目前未連接自走車或 LiDAR。本文件只記錄待辦，不表示已通過實車測試。所有行駛測試須由操作者確認場地、急停、看守人員後手動啟動，依 [實驗程序](experiment_protocol.md) 記錄原始資料。

| 項目 | 需要量測或記錄 | 完成條件 |
| --- | --- | --- |
| 車體外廓與 Footprint | 以 `base_link` 為原點量前、後、左、右最外側，含輪胎、支架、線材與負載；旋轉掃掠、padding | 另存候選 YAML，RViz 核對並寬敞場地驗證後才選用 |
| LiDAR 外參 | 雷射到 base_link 的 xyz/rpy、前方角、盲區、距離誤差 | 實物量測與 TF、scan 方向一致 |
| 底盤與里程計 | 左右輪實際有效半徑、輪距、MCU encoder 尺度、低速死區、直線與旋轉實測距離 | 同步保存實體量測與 odom，不把 odom 當真值 |
| DWB 直線穩定性 | `/plan`、`/amcl_pose`、`/odom`、`/nav2_cmd_vel`、`/cmd_vel`、Relay 診斷與 bag | 控制變因比較 Baseline、速度匹配、Prediction、Alignment 的 MAE/RMSE、角速度符號切換與完成率 |
| 10 Hz 控制頻率 | Prediction 組 CPU 使用率、命令時間間隔、控制器 missed rate log | 實際運行時維持預期頻率 |
| Costmap 與安全距離 | 狹窄走廊兩側淨距、障礙層、inflation、Relay 最小距離 | 找出規劃可過但 Relay 停止的場景；不得降低 0.40 m 門檻 |
| Recovery 與停止 | Wait/清圖後是否能重規劃、失敗是否停止、Spin 的旋轉掃掠安全性 | 候選無移動 Recovery 先驗證；Spin 若要重新引入需單獨風險評估 |
| 導航終點 | Goal Checker 0.25 m、DWB 0.15 m 差異 | 記錄終點位置、航向誤差與是否持續旋轉 |
| 完整環形路線 | 每段路線、初始姿態、地圖版本、電量、路況、停車原因 | 重複實驗的成功率與時間；保留失敗資料 |

當前 `robot_radius=0.25 m` 是既有設定；URDF 車體盒 0.46 × 0.39 m 的角落約 0.30 m，已呈現模型落差，且 URDF 未證明實物尺寸。勿將工具產生的 Footprint 直接當作已驗證安全設定。
