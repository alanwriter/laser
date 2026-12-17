# 文件總覽

這個 repo 同時保存：Mac 雷射雲台、LiDAR 工具、三車編隊的 Pi 程式、Nano 韌體建置檔與實驗資料。
Nano 原始碼另存在 [Arduino-ugv](https://github.com/alanwriter/Arduino-ugv)。

## 我想知道……

| 問題 | 看這裡 |
|---|---|
| 最近做了什麼？某天改了什麼？ | [研究日誌 CHANGELOG.md](CHANGELOG.md) |
| 每台車現在裝什麼程式／韌體？ | [部署狀態 DEPLOYMENT.md](DEPLOYMENT.md) |
| 做過哪些實驗、結果如何、資料在哪？ | [實驗索引 EXPERIMENTS.md](EXPERIMENTS.md) |
| 腳位、接線、輪徑、SSH 主機？ | [硬體配置 HARDWARE.md](HARDWARE.md) |
| F2 新支架長什麼樣？ | [雙軸連續旋轉概念模型、尺寸與拆解](../design/f2-gimbal/README.md) |
| 還有哪些問題沒解決？ | [已知問題 KNOWN_ISSUES.md](KNOWN_ISSUES.md) |
| 某個參數為什麼這樣設？ | [技術決策 DECISIONS.md](DECISIONS.md) |
| 接下來要做什麼？ | [研究路線 ROADMAP.md](ROADMAP.md)、GitHub Issues |
| 怎麼寫 commit、打 tag、看版本差異？ | [版本管理指南 GIT_GUIDE.md](GIT_GUIDE.md) |
| 論文資料（簡報、碩論、影片）在哪？ | [THESIS_MATERIALS.md](THESIS_MATERIALS.md) |
| 郭振華老師有哪些編隊研究？怎麼查臺灣學者的論文與計畫？ | [編隊控制文獻與三車專案對照](../analysis/2026-12-17-guo-formation-survey/README.md) |
| 怎麼操作三車？ | [`pi_rover/RUNBOOK.md`](../pi_rover/RUNBOOK.md)、[`pi_rover/CALIBRATION_PLAN.md`](../pi_rover/CALIBRATION_PLAN.md) |
| 軌跡圖怎麼畫？ | [`pi_rover/PLOT_CONVENTIONS.md`](../pi_rover/PLOT_CONVENTIONS.md) |
| F2 雷射對準程式怎麼分工、怎麼跑？ | [LASER_AIM.md](LASER_AIM.md) |
| Mac 雷射雲台原始專案？ | [根目錄 README.md](../README.md)、`vision_pointer.py` |

## 資料夾

| 資料夾 | 內容 |
|---|---|
| `pi_rover/` | 三車 Pi 程式與單元測試 |
| `analysis/` | 每次實驗或分析一個資料夾：`YYYY-MM-DD-主題/README.md` |
| `firmware/` | Nano 韌體 patch 與燒錄 HEX（`builds/日期/`） |
| `backups/` | 燒錄或部署前的快照，**不代表目前狀態** |
| `tools/` | 輔助腳本，例如 `rover_inventory.sh`（唯讀盤點三台 Pi） |
| `docs/` | 本目錄 |
| `recordings/` | 本機影片與照片，**不進 Git** |

## 四種狀態不能混用

**GitHub 分支、Mac 工作樹、Pi 上的程式、Nano 已燒錄映像**是四種不同狀態，任何一種都不能自動代表另外三種。
要知道車上是什麼，看 [部署狀態](DEPLOYMENT.md) 的確認日期，必要時重新盤點。
