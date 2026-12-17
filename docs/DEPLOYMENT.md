# 部署狀態：每台車現在裝什麼

> **GitHub 分支、Mac 工作樹、Pi 上的程式、Nano 已燒錄映像是四種不同狀態**，任何一種都不能自動代表另外三種。
> 這份只寫**最後一次確認**的狀態，並標明確認日期與方法。部署或燒錄後要更新這裡，並在 [研究日誌](CHANGELOG.md) 留一行。
> 用 [`tools/rover_inventory.sh`](../tools/rover_inventory.sh) 唯讀盤點三台 Pi（需開機、連網）。

最後更新：2026-12-16

## 一、目前狀態總表

| 車 | Pi 程式（`~/pi_rover/`） | 最後確認 | Nano 韌體 | 最後確認 |
|---|---|---|---|---|
| Leader | breadcrumb 分支 `7d1ea22`（`0.3.0-dev+breadcrumb`，平滑視窗 160 mm） | 2026-11-24 部署紀錄（**未重新盤點**） | 標籤 `flashed-2026-11-18-leader`：逐輪前饋＋輪徑 74.64 mm＋開機 MPU 重試五次（HEX `a3e804b4…`） | 2026-11-19 乾淨重編與車上 HEX 逐位元組相同 |
| F1 | 同上 `7d1ea22` | 2026-11-24 部署紀錄（**未重新盤點**） | 標籤 `flashed-2026-11-18-f1`：逐輪前饋＋輪徑 74.30 mm，**無**開機重試（HEX `631bb5a7…`） | 同上 |
| F2 | 同上 `7d1ea22` | **2026-12-16** 七支程式與 `7d1ea22` 逐位元組相同 | 標籤 `flashed-2026-11-18-f2`：逐輪前饋＋輪徑 75.05 mm，無開機重試（HEX `79f985ef…`） | 2026-11-19 |

- Nano 原始碼在 `alanwriter/Arduino-ugv` 的 `leader1-pi-usb`／`follower1-pi-usb`／`follower2-pi-usb` 分支，
  燒錄映像與建置說明在 [`firmware/builds/2026-11-18/`](../firmware/builds/2026-11-18/README.md)。
- 燒錄前備份：`backups/2026-11-18-pre-*`。
- Pi 上舊檔備份：`~/pi_rover/backups/2026-11-24-pre-breadcrumb/`。

## 二、Mac repo 有、但車上還沒有的變更

| 變更 | commit | 狀態 |
|---|---|---|
| breadcrumb 平滑視窗預設 160 → 300 mm（`0.3.1-dev+breadcrumb`，`--breadcrumb-window-mm`） | `25cea85` | **未部署** |

用 `git diff 7d1ea22 HEAD --stat -- pi_rover/` 可以看完整差異。

## 三、F2 雲台（2026-12-17）

- 雲台程式只在桌測時用 SSH 臨時執行，**沒有部署成常駐程式**，沒有 systemd 服務。
- F2 Pi：Raspberry Pi 4 Model B Rev 1.5、Debian 13 trixie、Linux 6.18.34+rpt-rpi-v8、Python 3.13.5、
  `python3-lgpio 0.2.2`、`rpicam-apps-lite 1.12.0`；系統 Python 沒有 cv2／numpy／picamera2。
- **硬體 PWM 已啟用（2026-12-17 13:39 重開後確認）**：`/boot/firmware/config.txt` 的 `[all]` 加了
  `dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4`，原檔備份 `config.txt.bak-20261217`；
  `pwmchip0` 兩通道，GPIO12／13 = PWM0_0／PWM0_1，`export` 屬 gpio 群組（不需 sudo）。
- 對準用的 `pi_rover/f2_hold_worker.py` 每次由 Mac 複製到 F2 `/tmp` 執行，不在 `~/pi_rover/`。

## 四、部署歷史

| 日期 | 車 | 內容 | 紀錄 |
|---|---|---|---|
| 2026-12-17 | F2 Pi | 開機設定加硬體 PWM overlay（GPIO12／13） | [F2 雷射對準](../analysis/2026-12-17-f2-laser-aim/README.md) |
| 2026-11-24 | 三台 Pi | 部署 breadcrumb 分支 `7d1ea22` | [breadcrumb 紀錄](../analysis/2026-11-24-breadcrumb-path/README.md) |
| 2026-11-18 | 三台 Nano | 各自 2 m 比例等效輪徑 | [輪徑驗收](../analysis/2026-11-18-wheel-diameter-2m/README.md) |
| 2026-11-18 | F1、F2 Nano | 逐輪速度前饋 | [`firmware/builds/2026-11-18/`](../firmware/builds/2026-11-18/README.md) |
| 2026-11-17 | Leader Nano | 逐輪速度前饋 | commit `931af63` |
| 2026-11-17 | F1、F2 Pi | 複製 `leader_straight_calibration.py`（SHA `018e70a3…`）量直線 | — |
| 2026-11-12 | 三台 Pi | `0.2.0-dev+left-turn` | [2026-11-12 韌體盤點](../analysis/2026-11-12-firmware-inventory.md) |
| 2026-11-12 | 三台 Nano | 純 MPU 航向（`CONFIG` 第九欄 1.00）；Leader 另加開機 MPU 重試 | 同上 |

## 五、怎麼更新這份文件

1. 三台 Pi 開機連網後，在 Mac 執行：`tools/rover_inventory.sh > /tmp/inventory.txt`（只讀，不動車）。
2. 對照輸出的檔案 SHA 與 `git log`，把「目前狀態總表」改成新的結果和日期。
3. 如果有新部署，在「部署歷史」加一列，commit 標題寫 `YYYY-MM-DD 部署：…`。
