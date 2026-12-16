# laser 專案工作約定

> 這份是 AI（Codex、Claude Code、Copilot）每次對話都會讀的**精簡規則與目錄**。
> 歷史實驗經過、目前部署版本、硬體細節都在 `docs/`，需要時再讀；不要把歷史細節加回這裡。

## 後續工作方式

本專案的程式、分析與文件工作，使用
`.agents/skills/karpathy-guidelines/SKILL.md` 的原則：釐清關鍵假設與取捨、
採用足夠簡單的作法、只修改任務相關內容，並依可驗證的完成條件檢查結果。
小修改按實際需要從簡；三車實驗仍依下列實車操作與安全約定執行。

## 新對話先讀

這個資料夾控制三台實體差速車（Leader、F1、F2）。新對話先讀：

1. [`docs/README.md`](docs/README.md)：文件總覽。
2. [`docs/DEPLOYMENT.md`](docs/DEPLOYMENT.md)：每台車**現在**裝什麼程式與韌體、最後確認日期。
3. [`docs/KNOWN_ISSUES.md`](docs/KNOWN_ISSUES.md)：還沒解決的問題。
4. [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md) 最上面一列（最近一次實驗）及其 README。
5. 要上車時：`pi_rover/RUNBOOK.md`、`pi_rover/CALIBRATION_PLAN.md`、`pi_rover/PLOT_CONVENTIONS.md`；
   歷史 A/B 操作另見 `analysis/2026-10-29-f1-f2-theory/next_run_sop_draft.md`。

**不要把上一段對話的模擬或備份當作目前的實車狀態；也不要把專案記錄當成物理狀態的量測證據。**

論文本身的資料（會議簡報、前作碩論、參考文獻 PDF、實驗影片）在使用者本機
`~/Downloads/碩士論文/`，不進 Git；內容與閱讀順序見 `docs/THESIS_MATERIALS.md`。
討論論文方向、章節或任務層設計前先讀該索引列出的 8/26、9/7 簡報與前作碩論。

## 三車實驗的固定規則

- **座標與畫圖**：三車座標點定義在 **MPU6050**。車體長 250 mm、寬 150 mm，MPU 距車頭
  100 mm，故圖上以 MPU 點為錨、車頭 +100 mm／車尾 −150 mm／左右 ±75 mm，
  依 CSV 航向旋轉半透明虛線車體。以後的軌跡圖都同時標點與車體外框；這只改
  圖的幾何呈現，不平移 CSV 座標或暗改控制器。詳見 `pi_rover/PLOT_CONVENTIONS.md`；
  GitHub Copilot 的對應提示在 `.github/copilot-instructions.md`。
- **RESET 後不能動車**：`FOLLOWER-1`／`FOLLOWER-2` 會在最終位置 RESET 里程計；RESET 後若車被搬動或轉動，
  先停止，重新建立起點，不能拿那趟資料公平比較控制器。
- **車上估計不是地面真值**：時間對上不代表相對距離對上。CSV 路徑一律標為車上里程估計；
  斜拍影片不能當毫米級地面真值。近接停止門檻 250 mm 是車上估計的 MPU 點距離，不是真實車身間隙。
- **打滑試次排除**：操作者若觀察到輪胎空轉或車體滑移，該趟標記無效並重做；
  有效試次的誤差分析不再以打滑作解釋。保留無效試次的原始紀錄與排除原因，
  不混入每輪 PWM→TPS 曲線、里程比例或控制器比較。
- **輪速判讀**：TT 馬達左右輪同 PWM 轉速不同是正常待量測特性；`MOTOR` 是開環 PWM，
  單靠 count 差不能判定機械卡住。判斷控制能力要比較閉環 `VELOCITY` 的左右目標／實測 TPS 與 PWM。
- **路線設計**：新路線先問場地尺寸、畫圖給使用者確認（已知場地：Leader 起點前約 2 m、左約 1.2 m）；
  F1/F2 的速度特性和 Leader 一致之前不跑三車編隊。
- **底層已定版**（`baseline-2026-11-18`）：之後底層只修會擋住任務的問題；
  工作重心是雲台＋雷射與任務層（發現目標、派遣、確認、改派）。

## 紀錄怎麼寫（每次做完事都要做）

- commit 標題用中文：`YYYY-MM-DD 類別：做了什麼`（類別：實驗／分析／程式／韌體／部署／文件／設定）。
  舊的英文 commit 不改寫。完整規則見 [`docs/GIT_GUIDE.md`](docs/GIT_GUIDE.md)。
- 研究日誌 [`docs/CHANGELOG.md`](docs/CHANGELOG.md) 由 `python3 tools/changelog.py` 自動產生，不要手改；
  一段工作結束後執行它，並以 `YYYY-MM-DD 文件：更新研究日誌` commit。當天標題加在 `docs/changelog_titles.tsv`。
- 實車實驗：新增 `analysis/YYYY-MM-DD-主題/README.md`，並在 `docs/EXPERIMENTS.md` 加一列。
- 部署或燒錄：更新 `docs/DEPLOYMENT.md`（可用 `tools/rover_inventory.sh` 唯讀盤點）。
- 硬體、接線：`docs/HARDWARE.md`；問題：`docs/KNOWN_ISSUES.md`；重要取捨：`docs/DECISIONS.md`；
  方向：`docs/ROADMAP.md`；細項待辦：GitHub Issues。
- 狀態類文件只寫**最新狀態＋確認日期**；舊狀態留在研究日誌與實驗 README，不要堆在這份 AGENTS.md。

## 使用者偏好的試跑節奏

- 使用者優先想看三車**畫面上平順、間距清楚、沒有近接**，不要求這套低成本
  輪速＋MPU 系統達到毫米級地面定位。擬議的較寬 ±600 mm 車道、30 mm/s
  單次 S 彎展示配置見 `analysis/2026-10-29-f1-f2-theory/visual_demo_proposal.md`；
  它尚未改實車設定，不能直接把車放遠而沿用 ±400 mm 目標。
- 使用者偏好每個階段開新對話。這裡的「跑」或「試跑」代表**這一趟**的啟動授權：
  三台車已在可短暫移動的淨空測試區、車體靜止、馬達斷電方式可及；
  他接受三台車在地面依序做短暫馬達／編碼器預檢，並會在測完後把車放回標記。
  **車輪全程接觸地面**，不要稱作架空。
- 目標是在收到「跑」後 **3 分鐘內開始實際行走**（三台無故障且使用者及時放回起點時）。
  先並行做唯讀連線、版本、USB、殘留程序檢查；再批次完成校正與依序馬達預檢。
  既有程式內的 `CALIBRATE`／`MOTOR` 字串提示由這一趟的授權涵蓋，
  **不要每台車再向使用者問一次**。馬達預檢可能使接地的車短暫移動，應逐台執行、
  監看 STOP 與預檢旗標，不要同時測三台。
- 三台預檢都通過後，**只問一次合併的最終確認**：「三台已放回起點標記、車頭平行、
  路徑淨空、斷電可及，現在出發嗎？」收到肯定答覆後，立即依序送
  `FOLLOWER-1`、`FOLLOWER-2`（各自 RESET）與 Leader 的 `WAVE-3`；
  這之間不要再要求逐台確認，也不要再搬動車。
- 任何 IMU、編碼器、USB、網路或安全旗標出錯，先 STOP 並報告，不進入最終出發確認。
  如果工具的自動審核拒絕實體動作，不能繞過；只向使用者說明一次阻擋原因與必要的下一步。
- 現行 `RUNBOOK.md` 和程式的 `MOTOR` 文字仍寫「架空兩輪」，與使用者選擇的
  接地預檢不同。操作時應明確按**接地短暫移動**來評估風險並持續改善提示；
  不可假稱車輪已架空，也不可把專案記錄當成物理狀態的量測證據。
