# 硬體配置

> 這份只寫**目前**的硬體配置。硬體改了就直接改這裡，並在 [研究日誌](CHANGELOG.md) 留一行。
> 每台車上裝的是哪個程式／韌體版本，寫在 [部署狀態](DEPLOYMENT.md)。

最後更新：2026-12-16

## 一、三台車共通

| 項目 | 規格 |
|---|---|
| 車名 | Leader、F1（Follower-1）、F2（Follower-2） |
| 上層 | Raspberry Pi：路徑、編隊、紀錄；以 USB 序列（115200 baud）控制 Nano |
| 下層 | Arduino Nano（CH340 USB）：encoder 中斷、輪速控制、MPU6050、里程、馬達安全停止、L298N |
| 馬達 | 兩顆 TT 馬達＋正交 encoder；同 PWM 左右輪速不同是正常特性，要逐車逐輪量 |
| 車與車通訊 | Leader 用 UDP 單播給 F1／F2 |

### 座標與車體外框（畫圖必守）

- 每台車的座標點定義在 **MPU6050**。車體長 250 mm、寬 150 mm，MPU 距車頭 100 mm。
- 圖上以 MPU 點為錨：車頭 +100 mm、車尾 −150 mm、左右 ±75 mm，依 CSV 航向旋轉半透明虛線車體。
- 這只改圖的呈現，**不平移 CSV 座標、不改控制器**。細節見 [`pi_rover/PLOT_CONVENTIONS.md`](../pi_rover/PLOT_CONVENTIONS.md)；
  Copilot 的對應提示在 [`.github/copilot-instructions.md`](../.github/copilot-instructions.md)。

### 隊形

| 車 | 相對 Leader 位置 | 控制器 |
|---|---|---|
| F1 | 左後 `(−400, +400)` mm | 路徑跟隨器（breadcrumb／analytic 可選） |
| F2 | 右後 `(−400, −400)` mm | 同上 |

`FOLLOWER-1`／`FOLLOWER-2` 會在最終位置 RESET 里程計；RESET 後車被搬動或轉動就要停止、重新建立起點。

## 二、車體 Nano 腳位（三台相同，已焊接固定）

| 腳位 | 用途 |
|---|---|
| D0、D1 | USB 序列給 Pi，不接其他硬體 |
| D2／D8 | 左輪 encoder A／B |
| D7／D12 | 右輪 encoder A／B |
| D3、D4 | L298N IN1、IN2（左輪方向） |
| D5、D6 | L298N IN3、IN4（右輪方向） |
| D9、D10 | L298N ENA、ENB（左右輪 PWM，Timer1）→ **不能再接舵機** |
| A4、A5 | MPU6050 SDA、SCL |
| D11、D13、A0–A3 | 未使用（A6／A7 只能類比輸入） |

來源：`alanwriter/Arduino-ugv` 的 `docs/current_pin_map.md` 與 `src/vehicle_profile.h`。

## 三、校正後的等效輪徑（2026-11-18 起）

| 車 | 等效輪徑 | 依據 |
|---|---:|---|
| Leader | 74.64 mm | 各車自己的 2 m 地面／車上比例 |
| F1 | 74.30 mm | 同上 |
| F2 | 75.05 mm | 同上 |

從此 **Pi 路線參數直接用地面尺寸**（不再除以 1.140）。實驗室可用場地：從 Leader 起點往前約 2 m、往左約 1.2 m。

## 四、各車額外裝置

### Leader：RPLIDAR S3

- 已安裝 S3（CP2102N USB），**目前不使用**：2026-11-16 靜止掃描串流解析失敗，同一分鐘 Nano USB 斷線重連。
  見 [已知問題](KNOWN_ISSUES.md)。

### F2：二軸雷射雲台（2026-12-16 桌測中）

| 線 | 接到 F2 Pi（Raspberry Pi 4 Model B Rev 1.5） |
|---|---|
| Pan 舵機（MG90S）訊號 | 實體 pin 32／GPIO12 |
| Tilt 舵機（MG90S）訊號 | 實體 pin 33／GPIO13 |
| 兩顆舵機 +5V | pin 2、pin 4（**暫時**由 Pi 供電） |
| 兩顆舵機 GND | pin 6、pin 34 |
| HW-493 雷射 | 測試時斷電；尚未由 Pi 控制開關 |

- Pi 控制方式：`lgpio`（`gpiochip0`），目前是軟體定時 PWM；硬體 PWM overlay 尚未啟用。
- 舵機暫用 Pi 5V，長期負載未驗證。出現 `vcgencmd get_throttled` 非 0、Pi 當機或 Nano USB 斷線時，
  改用電池＋降壓模組（5.0–5.5 V）供電。
- 機構：90°／90° 時面板朝車後上方，**還沒找到水平朝前的位置**。測試結果見
  [F2 雲台桌測](../analysis/2026-12-16-f2-gimbal/README.md)。
- 雷射若要由 Pi 控制：GPIO17（pin 11）經 1 kΩ 接 NPN 基極，NPN 接在 HW-493 的 − 與 GND 之間。
  **不要把 GPIO 直接接到帶 5V 的地方**。

### Leader／F1：尚未改裝雲台

## 五、連線

| 車 | SSH 別名（Mac 的 `~/.ssh/config`） | 備註 |
|---|---|---|
| Leader | `pi-leader` | `pi-leader.local` 解析失敗時用 IP `192.168.1.166`（port 1144） |
| F1 | `pi-follower1` | |
| F2 | `pi-follower2` | |

- Pi 上沒有 tmux；遠端送提示字用 `tail -f 輸入檔 | python3 -u …`。
- 每片 Nano 用 `/dev/serial/by-id/` 或 `/dev/serial/by-path/` 指定，**不要用 `/dev/ttyUSB0`**（重開後會換號）。

## 六、電源與共地

- 馬達電源接 L298N；Pi 用獨立穩定 5V；Nano 由 Pi USB 供電。
- 所有 GND 共地：L298N、Nano、encoder、舵機電源。
- 舵機、馬達都不能從 Nano 5V 腳取電。
