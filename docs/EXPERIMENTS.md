# 實驗索引

每次實驗一列，**新的在上面**。細節、原始 CSV、圖與限制都在各資料夾的 README。

**狀態圖例**：✅ 完成（有效） ⚠️ 完成但有限制，只能診斷 ❌ 無效或中止 🧪 只有離線模擬、沒上車

> 所有距離、誤差除非另外註明，都是**車上 encoder＋MPU 估計**，不是地面真值。
> 影片多為斜拍，不能量到公分級誤差。

## 資料夾命名規則

`analysis/YYYY-MM-DD-主題/`，裡面至少有 `README.md`，開頭寫：目的、現場條件、Pi／Nano 版本、結果、限制。
實車原始資料放 `real_run_HHMMSSZ/`（UTC 時間）。影片等大檔放本機 `recordings/`，不進 Git。

## 雷射雲台與任務層

| 日期 | 實驗 | 狀態 | 結果摘要 | 資料夾 |
|---|---|---|---|---|
| 2026-12-17 | F2 雷射自動對準綠色 X | ⚠️ | 鏡頭固定、雷射在雲台；改硬體 PWM＋從低角度接近後，羅盤搜尋 27.7→1.4 px；找平面掃描 91 姿態命中 21，跳躍後未見紅點。Tilt 92° 以上無作用 | [2026-12-17-f2-laser-aim](../analysis/2026-12-17-f2-laser-aim/README.md) |
| 2026-12-17 | 三車靜態觀察流程 | 🧪 | Mac 合成畫面，F2 回傳非 X 形後改派 F1，驗證完成。未連車 | [2026-12-17-observation-demo](../analysis/2026-12-17-observation-demo/README.md) |
| 2026-12-16 | F2 雲台桌面測試 | ⚠️ | Pi 直接控制兩顆 MG90S；Pan 20–160° 都走得到；Tilt 在 20–90° 之間有動、指令往上時停在 60° 附近；面板沒找到水平朝前的位置 | [2026-12-16-f2-gimbal](../analysis/2026-12-16-f2-gimbal/README.md) |

## 三車編隊

| 日期 | 實驗 | 狀態 | 結果摘要 | 資料夾 |
|---|---|---|---|---|
| 2026-11-24 | 三次左轉的控制器誤差分析（B、D、D'） | 🧪 分析 | Follower e_y RMS 4–16 mm；直線不比彎道小；三台都有 13–16 s 週期擺動 | [2026-11-24-turn-controller-errors](../analysis/2026-11-24-turn-controller-errors/README.md) |
| 2026-11-24 | breadcrumb 路徑 D 三車實跑（08:40:14Z） | ✅ | 無安全停止；F1 橫向最大 14 mm、F2 33 mm；參考車道只多 3–4 mm，誤差主要是自身擺動 | [2026-11-24-breadcrumb-path](../analysis/2026-11-24-breadcrumb-path/README.md) |
| 2026-11-18 | 場地內左轉：候選 B（12:23Z）、D（12:33Z） | ✅ | 兩趟都完成、無安全停止；車上終點與模擬幾乎重合；地面真值未核對 | [2026-11-18-left-turn-site](../analysis/2026-11-18-left-turn-site/README.md)、[總整理](../analysis/2026-11-18-SUMMARY.md) |
| 2026-11-18 | 大左轉（1.140 比例，11:01Z） | ❌ | 路線需 3.9 m、場地只有 2 m，Leader 撞牆；F1／F2 舊韌體跑太快觸發安全停止 | [2026-11-18-left-turn-scaled](../analysis/2026-11-18-left-turn-scaled/README.md) |
| 2026-11-12 | 縮小左轉 `left_turn_v1`（09:43:29Z） | ❌ | 操作者喊停；左側兩車接觸但車上估距 ≥423 mm；F2 過遠停止；Leader 輪差與 MPU 航向分離 | [2026-11-12-compact-left-turn](../analysis/2026-11-12-compact-left-turn/README.md) |
| 2026-11-12 | 縮小左轉前兩次預檢 | ❌ | Leader MPU 開機間歇抓不到，未行走；之後燒錄開機重試 | 同上（`preflight_abort_leader_imu.md`） |
| 2026-11-12 | 直走 1.5 m＋左轉＋直走 1 m 候選 | 🧪 | 只有離線候選，未部署 | [2026-11-12-straight-left-turn](../analysis/2026-11-12-straight-left-turn/README.md) |
| 2026-10-29 | F1 舊／F2 新：第三趟（08:40:14Z） | ⚠️ | 影片時間對得上但相對距離對不上：影片中 F1 幾乎貼 Leader，CSV 推算仍隔 ~203 mm | [2026-10-29-f1-f2-theory](../analysis/2026-10-29-f1-f2-theory/README.md)（`real_run_084014Z/`） |
| 2026-10-29 | F1 舊／F2 新：第二趟（07:47:22Z） | ⚠️ | Leader 正常完成；F1／F2 目標距離中位數 245／52 mm；無地面真值 | 同上（`real_run_074722Z/`） |
| 2026-10-29 | F1 舊／F2 新：第一趟 | ❌ | F2 RESET 後被移動、起跑航向 −81.9°，只供診斷 | 同上（`real_run_071301Z/`） |
| 2026-10-29 | 重跑前預檢 | ❌ | F1 右輪明顯較慢，中止 | 同上（`preflight_abort_f1_right_wheel.md`） |
| 2026-10-29 | 理論模擬、1.5 m 緩路線、±600 mm 展示隊形 | 🧪 | 離線比較 | 同上、`route_candidate_1500/`、`visual_demo_proposal.md` |
| 2026-10-29 | normal-follow v0.1.0 模擬 | 🧪 | 兩台都用路徑切線的候選 | [normal-follow-v0.1.0-simulation](../analysis/normal-follow-v0.1.0-simulation/) |
| 2026-10-13 | 三車第一次編隊軌跡 | ⚠️ | 三台 CSV 與軌跡圖 | [2026-10-13-three-rover](../analysis/2026-10-13-three-rover/) |

## 底層校正（輪速、里程、輪徑）

| 日期 | 實驗 | 狀態 | 結果摘要 | 資料夾 |
|---|---|---|---|---|
| 2026-11-18 | 三台各自輪徑的 2 m 驗收 | ✅ | Leader 地面 200 cm；F1／F2 差幾公分；輪速 0.96–1.00 倍目標 | [2026-11-18-wheel-diameter-2m](../analysis/2026-11-18-wheel-diameter-2m/README.md) |
| 2026-11-18 | F1 逐輪前饋 1 m 驗證 | ✅ | 原始 CSV 與地面讀值 | [2026-11-18-follower-feedforward-verify](../analysis/2026-11-18-follower-feedforward-verify/) |
| 2026-11-18 | F1／F2 直線里程比例 | ✅ | 三台「地面 = a × 車上 + b」斜率都是 1.140；一趟 F2 卡住標無效 | [2026-11-18-follower-straight](../analysis/2026-11-18-follower-straight/README.md) |
| 2026-11-17 | Leader 速度命令 → PWM | 🧪 分析 | 舊韌體低速實測輪速約為目標的 2 倍 | [2026-11-17-velocity-pwm](../analysis/2026-11-17-velocity-pwm/README.md) |
| 2026-11-17 | Leader 前饋初測 | ⚠️ | 20 cm 等輪速，現場約右偏 5 cm | [2026-11-17-leader-feedforward-trial](../analysis/2026-11-17-leader-feedforward-trial/) |
| 2026-11-17 | Leader 2 m 右起始 1.5 波 | ✅ | 地面前進 200 cm；影片與車上定位比較 | [2026-11-17-sine-right-run](../analysis/2026-11-17-sine-right-run/README.md) |
| 2026-11-16 | Leader 1.5 波 sine 候選 | 🧪 | 振幅 70 mm 路線設計 | [2026-11-16-sine-1p5-candidate](../analysis/2026-11-16-sine-1p5-candidate/README.md) |
| 2026-11-16 | Leader 1742 mm 停車點比例驗證 | ✅ | 用 k=1.1483 換算停車點 | [2026-11-16-straight-scale-trial](../analysis/2026-11-16-straight-scale-trial/README.md) |
| 2026-11-16 | 等輪速 `VELOCITY 18,18` 40 cm | ❌ | 223 mm 處航向 −20.3° 觸發護欄停止 | [2026-11-16-motor-curves](../analysis/2026-11-16-motor-curves/README.md) |
| 2026-11-16 | Leader 低 PWM 接地掃描 | ⚠️ | PWM 25–50 靜止起步幾乎不動；PWM 40 航向超 20° 自動停止 | [2026-11-16-leader-pwm-sweep](../analysis/2026-11-16-leader-pwm-sweep/README.md) |
| 2026-11-16 | Leader 1 m 精讀 | ✅ | 地面 116 cm（尺讀） | [2026-11-16-straight-1m-precise](../analysis/2026-11-16-straight-1m-precise/README.md) |
| 2026-11-16 | Leader 1 m、18 mm/s | ✅ | 地面約 115 cm，地面／里程約 1.146 | [2026-11-16-straight-1m](../analysis/2026-11-16-straight-1m/README.md) |
| 2026-11-16 | Leader 2 m 重測（無錄影） | ✅ | 有航向修正模式重跑 | [2026-11-16-straight-2m-repeat](../analysis/2026-11-16-straight-2m-repeat/README.md) |
| 2026-11-16 | Leader 2 m、25 mm/s | ✅ | 地面約 230 cm，里程少記約 13% | [2026-11-16-straight-2m](../analysis/2026-11-16-straight-2m/README.md) |

## 感測器

| 日期 | 實驗 | 狀態 | 結果摘要 | 資料夾 |
|---|---|---|---|---|
| 2026-11-16 | Leader 光達靜止掃描 | ❌ | 串流解析失敗，0 圈有效資料；同一分鐘 Nano USB 斷線重連 | [2026-11-16-lidar-static](../analysis/2026-11-16-lidar-static/README.md) |
| 2026-11-09 | RPLIDAR S3 在 Mac 短掃描 | ✅ | 3 秒 42,700 筆、29 圈 | [2026-11-09-lidar-s3](../analysis/2026-11-09-lidar-s3/README.md) |

## 階段報告

- [三車編隊與底層控制：階段報告（截至 2026-11-18）](../analysis/PHASE_REPORT_2026-11-18.md)
- [2026-11-18 總整理](../analysis/2026-11-18-SUMMARY.md)
- [2026-11-12 韌體盤點](../analysis/2026-11-12-firmware-inventory.md)
