# F2 雷射對準：程式架構（基點 `laser-aim-2026-12-17`）

> 這份只寫**軟體**：誰在哪裡跑、怎麼溝通、怎麼執行、產出什麼、還有哪些純軟體問題。
> 數學推導與方法比較放在 Notion「子系統｜雷射雲台視覺伺服」下的 2026-12-17 子頁；
> 實驗經過與數字在 [analysis/2026-12-17-f2-laser-aim](../analysis/2026-12-17-f2-laser-aim/README.md)。
> 最後確認：2026-12-17。

## 硬體前提（現況，臨時支架）

- 鏡頭 OV5647 **固定**，不跟雷射轉；畫面需轉 180° 才是正的。雷射在 MG90S 雙軸雲台上。
- Pan = GPIO12（PWM0_0）、Tilt = GPIO13（PWM0_1），F2 已啟用 `dtoverlay=pwm-2chan`（見 [部署狀態](DEPLOYMENT.md)）。
- Tilt 指令約 92° 以上紅點不再移動；臨時支架與鏡頭會慢慢漂移。

## 誰在哪裡跑

```text
Mac（.venv，OpenCV/NumPy）                          F2 Pi 4（系統 Python，無 OpenCV）
┌──────────────────────────────┐   ssh stdin/stdout   ┌─────────────────────────────┐
│ aim_f2_plane.py / refine.py  │ ───"pin angle"────▶ │ /tmp/f2_hold_worker.py      │
│  ├ go()：從低角度接近目標      │ ◀──"held pin a us"── │  └ /sys/class/pwm 硬體 PWM  │
│  ├ measure()：3 幀中位數       │                      │    （無 overlay 時退回 lgpio）│
│  └ 羅盤搜尋／平面掃描          │   ssh stdout (MJPEG) │                             │
│ aim_f2_map.Stream ◀───────────┼──────────────────────┤ rpicam-vid 1296×972 15 fps  │
│  └ 錄影 video.mjpeg(+times)   │                      │   --rotation 180 --ev -3    │
└──────────────────────────────┘                      └─────────────────────────────┘
```

- **影像在 Mac 算**：F2 純 Python 隔點掃色約 0.09 s／幀也跑得動，但目前流程用 Mac 的 OpenCV；
  F2 不需安裝任何套件。
- **worker 協定**：每行 `pin angle`（12/13、20–160°），回 `held pin angle us`；每行前檢查
  `throttled=0x0` 與 Nano USB 存在；stdin 關閉即停止脈衝（PWM enable=0）。
- **固定雜點**：開跑時在起點附近轉三個姿態，三張都在同一位置（<4 px）的紅色候選視為固定雜點。

## 模組

| 檔案 | 角色 | 狀態 |
|---|---|---|
| `aim_f2_loop.py` | `find_x()`（綠色 X，含 X 形檢查）、`WORKER` 路徑 | 函式沿用；主程式為第一版，已被取代 |
| `aim_f2_map.py` | `Stream`（MJPEG 串流＋錄影）、`candidates()`（白核心＋紅暈／紅色小區塊） | 函式沿用；主程式（homography＋Broyden）已證實不適用 |
| `aim_f2_refine.py` | 從指定姿態做羅盤搜尋到 X 中心 | **可用**，1.4 px 的結果來自這支 |
| `aim_f2_plane.py` | 找平面（網格掃描）→ 平面四角 → 局部仿射跳躍 → 羅盤搜尋 | **報告用流程**；跳躍後找紅點仍有問題 |
| `aim_f2_path.py` | `find_paper()`；左上角起點版本 | 已被 plane 取代，保留 `find_paper()` |
| `pi_rover/f2_hold_worker.py` | F2 端持續保持舵機 | 可用 |
| `track_f2.py` | 另一工作階段的量測工具 | 參考 |

## 怎麼跑

```bash
# 找平面 → 對準（全程錄影）
.venv/bin/python aim_f2_plane.py --pan 100,148,4 --tilt 68,92,4 --home 114,92
# 只做對準（已知大概位置時）
.venv/bin/python aim_f2_refine.py --start 110,92 --expect 565,110 --step 4
```

輸出到 `recordings/2026-12-17-f2-aim/<種類>.HHMMSS/`（Mac 本地時間；不進 Git）：

| 檔案 | 內容 |
|---|---|
| `log.jsonl` | 每個事件一行，`t` 為相對開跑秒數 |
| `video.mjpeg` | 原始串流（每幀 JPEG 串接）；`video.mjpeg.times.json` 為每幀 Unix 時間（2026-12-17 晚間之後的版本才有） |
| `plane.mp4`／`plane.jpg` | 標註影片與總圖：紙面外框、掃描命中點、四角 C1–C4（pan, tilt）、X 中心、最終紅點 |
| `results.json` | 紙面、命中點、四角、對準結果、紅點軌跡 |

## 已知的純軟體問題

見 GitHub Issues（標籤「雲台」）：X 中心改用兩臂交叉點、`find_paper()` 啟發式、
平面掃描後跳躍找不到紅點、`aim_f2_*` 重複程式碼整併與離線重播測試。
