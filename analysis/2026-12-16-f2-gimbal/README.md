# 2026-12-16　F2 雲台桌面測試

操作者確認今天只有 F2 改裝雷射雲台，Leader 和 F1 尚未改裝。

在桌上固定 F2，Mac 用 iPhone「Alan相機」觀察支架，透過 SSH 讓 F2 的 Pi 4 直接控制兩顆 MG90S。測試時操作者確認雷射及輪馬達斷電，沒有對車體 Nano 發送命令。結束時最後指令為 90°／90°，兩軸已釋放，GPIO12、13 均低，`throttled=0x0`，Nano USB 仍在，沒有 Python 控制程序。這是當次結束時的狀態。

## F2 關機前盤點

2026-12-16 16:09（台北），SSH 主機 `pi-follower2`，Raspberry Pi 4 Model B Rev 1.5，Debian 13 trixie，Linux 6.18.34+rpt-rpi-v8 aarch64，Python 3.13.5。

- **車體**　`~/pi_rover/` 頂層七支 Python 程式均與 Git `7d1ea220fb57f541be906e4bb6ec316d13f907e1` 同名檔逐位元組一致。Mac 另存 `recordings/2026-12-16-f2-gimbal/pi_rover/`，未覆蓋工作樹。F2 入口 `follower2_formation.py` 使用 `follower_formation.py`，版本 `0.3.0-dev+breadcrumb`，平滑視窗預設 160 mm。其餘檔案為 `breadcrumb_path.py`、`wave_path.py`、`turn_path.py`、`leader_formation.py`、`leader_straight_calibration.py`。車體 Nano 為 CH340 USB，當時連到 `ttyUSB0`。本次未改車體程式或重燒 Nano。
- **雲台**　按操作者接線，Pan 接實體 pin 32／GPIO12，Tilt 接 pin 33／GPIO13。5V 用 pin 2、4，GND 用 pin 6、34。HW-493 測試時斷電，尚未由 Pi 切換電源。Pi 使用 `gpiochip0` 與 `python3-lgpio 0.2.2-1~rpt1+trixie`。未見 PWM overlay 設定或已註冊的 PWM 裝置。沒有發現以雲台或車體相關名稱註冊的 systemd 服務。當天以 SSH 臨時執行，未建立開機自啟。
- **暫存檔**　F2 的 `/tmp/servo_hold.py`、`servo_cmd`、`servo_hold.log` 已與 [session](session/) 下附加 .txt 的三個檔案比對 SHA-256。另將 `/tmp/view.jpg` 核對後存為 Mac 本機 `recordings/2026-12-16-f2-gimbal/f2_view.jpg`。重開機後不依賴 /tmp 保留內容。
- **影像**　Pi 有 `rpicam-apps-lite 1.12.0-1`、`python3-serial 3.5-2`，`camera_auto_detect=1`，當時系統 Python 找不到 cv2、numpy、picamera2。今日視覺分析由 Mac 完成。以上盤點涵蓋專案程式與環境，未製作整張 SD 卡映像。

## 實測結果

- Pan 在 Tilt 20°、90° 兩端都有走完 20°–160° 指令區間。140° 是指令跨度，實際機械轉角未校準。
- Tilt 在 Pan 125° 側拍，從 20° 增至 90° 的畫面投影約從 120.5° 變到 60.2°。繼續到 160°，釋放後都在約 60° 附近。80° 指令從兩個方向接近，相差約 8°。僅測 85°–95° 容易漏看其他區段的動作。原因未定位。
- 面板朝畫面正上方轉過去，測試中未找到水平朝前的位置。車頭方向按操作者描述推估。未量測光束、車身水平與光軸。單張斜拍不能直接得到三維角度。
- 連續雙軸 360° 是後續機構需求。沒有安裝新支架、啟用硬體 PWM、移植根目錄的 `vision_pointer.py` 或完成雷射電源控制。

![車身示意](vehicle.png)

## 程式與資料流

```text
iPhone → Mac OpenCV → 動作前、變化最大幀、釋放後照片
              │                           ↓
         capture.py ← 回覆              側拍邊線量測
              ↓ SSH                       ↓
        f2_worker.py                sweep.csv → replay.py + viewer.html
              ↓ lgpio                         → plot.py
        GPIO12 Pan / GPIO13 Tilt
```

- `session/` 保留原始文字快照。F2 的 `servo_hold.py`、`servo_cmd`、`servo_hold.log` 來自 /tmp，後兩者僅記錄早期的兩組指令與釋放。Mac 的 `grab.py`、`probe.py` 是相機診斷，`probe_range.py` 是最後一段補測的版本，保留當時的起始值與裁切位置。原始版本不作通用入口。
- `capture.py`、`f2_worker.py` 是實驗後整理的採集程式，尚未在實車重跑。Mac 透過 SSH 將 worker 送到 Pi 記憶體執行。每次只驅動一軸，Pi 端檢查主機、欠壓旗標、USB 和衝突程序，輸出有限脈衝後檢查結束、拉低及釋放。GPIO 取樣無法得知舵機實際角度。此流程使用軟體定時。
- 採集僅適用原固定鏡位 1280 × 720。影像檢查只能提示異常，雷射及輪馬達必須實體斷電，雲台周遭淨空。兩顆舵機在這次測試暫用 Pi 5V，未驗證長期負載。以空的本機 recordings 子目錄保存新資料，避免覆寫。本次整理版需指定相機、現場參考圖和上一組指令。輸入 p 或 t 加角度序列，q 結束。每步指令差不超過 10°。手動結束時需等當下這行指令處理完。
- `commands.csv` 有首輪 36 筆配對照片記錄，每次 50 Hz、16 週期。另有一次初始 Tilt 90° 在有限脈衝後多送零脈寬，lgpio 回報 bad PWM micros，確認兩腳低後改用完成狀態檢查。
- `sweep.csv` 有補測 108 筆，每次 50 Hz、8 週期，合計取樣 3179 幀。另一次 Tilt 30° 因紅色像素觸發暫停，已另拍 inspect30.jpg 複查並補測。兩份 CSV 的檔名記錄最近指令，不代表實測角。
- `highs` 是 GPIO 軟體取樣的上升次數。`peak`、`after` 分別為相對動作前局部影像最大變化與釋放後的變化像素數，門檻是任一通道差大於 45。最大變化幀與通電時間沒有硬體同步。
- `side_deg`、`peak_side_deg` 是釋放後、最大變化幀的投影角。僅 Pan 125° 的 44 筆側拍使用固定區域長邊線段方向中位數，向右 0°，向上 90°。其他方位以遞增曲線推估。圖中遞減曲線合併兩段，沒有把它當單趟連續測量。

## 離線重現

在本目錄執行 `python3 replay.py` 產生 `replay.html`，用瀏覽器直接開啟。只需 Python 標準庫，不連車。照片位於專案根目錄下的 `recordings/2026-12-16-f2-gimbal/range/`，依專案約定留在本機。缺少照片時仍能檢視模型與數值。

有原始照片與 OpenCV 時，執行 `python3 replay.py --check-images` 可重算 88 個投影角。執行 `python3 plot.py` 以 NumPy、Matplotlib 重畫車身示意和[往返曲線](sphere.png)，使用 macOS 黑體或系統預設字型。這些工具的鏡位、段落索引及圖說均針對當天紀錄。
