# 版本管理指南

這份說明本專案怎麼用 Git 記錄研究過程，以及怎麼閱讀版本變化。給使用者本人與 AI（Codex、Claude Code）共同遵守。

## 一、commit 標題格式（2026-12-15 起）

```text
YYYY-MM-DD 類別：做了什麼

- 細節一（選填）
- 細節二
```

| 類別 | 什麼時候用 | 範例 |
|---|---|---|
| 實驗 | 實車跑過，有新的 CSV／影片 | `2026-12-20 實驗：F2 雲台修正後重新掃描範圍` |
| 分析 | 離線計算、模擬、影片對照、畫圖 | `2026-12-21 分析：Follower 擺動週期與增益關係` |
| 程式 | 改 `pi_rover/` 等 Pi 程式 | `2026-12-22 程式：雲台改用硬體 PWM` |
| 韌體 | 改 Nano 原始碼或 patch | `2026-12-23 韌體：F1/F2 加開機 MPU 重試` |
| 部署 | 複製到 Pi、燒錄 Nano | `2026-12-24 部署：三台 Pi 更新到 0.3.1` |
| 文件 | 只改說明、紀錄 | `2026-12-25 文件：更新部署狀態` |
| 設定 | Git、CI、AI 規則、工具 | `2026-12-15 設定：加入 Karpathy 原則` |

- 日期用**事情發生的日期**（台北時間）。
- 一筆 commit 只做一件事；實驗資料和程式修改分開 commit。
- 舊 commit（2026-12-15 前）的英文標題**不改寫**，中文對照在 [研究日誌](CHANGELOG.md)。

## 二、每次做完事要更新哪裡

| 做了什麼 | 要更新 |
|---|---|
| 一段工作做完（可能好幾筆 commit） | 執行 `python3 tools/changelog.py` 重新產生 [研究日誌](CHANGELOG.md)，commit 標題寫 `YYYY-MM-DD 文件：更新研究日誌` |
| 實車實驗 | 新增 `analysis/YYYY-MM-DD-主題/README.md`；[實驗索引](EXPERIMENTS.md) 加一列 |
| 部署／燒錄 | [部署狀態](DEPLOYMENT.md) 的總表與部署歷史 |
| 改硬體或接線 | [硬體配置](HARDWARE.md) |
| 發現或解決問題 | [已知問題](KNOWN_ISSUES.md) |
| 做了重要取捨 | [技術決策](DECISIONS.md) |
| 驗證成功、值得回得去的版本 | 打 tag（見下方） |

研究日誌是**自動產生**的（`tools/changelog.py` 讀 `git log`）：
- 新 commit 只要標題符合上面的格式，就會自動出現在日誌裡，不用手寫。
- 舊英文 commit 的中文說明在 `docs/changelog_titles.tsv`；當天的標題（例如「F2 雷射雲台桌測」）也在這裡加一列 `date<TAB>日期<TAB>標題`。
- 標題不符合格式的 commit 會顯示「（待翻譯）」，到 tsv 補一列即可。
- `python3 tools/changelog.py --check` 可以檢查日誌是不是最新。

## 三、版本標籤（tag）

**驗證成功、以後可能要回去的版本**才打 tag。命名：`主題-YYYY-MM-DD`。

```bash
git tag -a gimbal-f2-range-2026-12-20 -m "F2 雲台修正後，90/90 朝前水平"
git push origin gimbal-f2-range-2026-12-20
git tag -n1                       # 列出所有 tag 與說明
git checkout baseline-2026-11-18  # 回到某個 tag 看當時的程式（看完 git switch - 回來）
```

現有 tag 見 [研究日誌](CHANGELOG.md) 的 🏷️ 記號。

## 四、分支

| 分支 | 用途 |
|---|---|
| `main` | 穩定、可展示的版本（目前＝`baseline-2026-11-18` 之後一筆） |
| `breadcrumb-path/v0.1` | 目前開發中：breadcrumb 編隊＋雲台＋文件整理 |
| `normal-follow/v0.1.0` | 歷史：新版編隊控制器開發 |

新的獨立工作（例如任務層）再開新分支：`git switch -c feature/task-layer`。
驗證成功後合併回 `main`，並打 tag。

## 五、常用功能

### 比較兩個版本：`git diff`
```bash
git diff 7d1ea22 HEAD --stat -- pi_rover/   # 車上版本和現在差了哪些檔案
git diff baseline-2026-11-18 HEAD -- pi_rover/follower_formation.py
```

### 查某一行為什麼這樣寫：`git blame`、`git log -S`
```bash
git blame -L 40,60 pi_rover/follower_formation.py
git log -S "breadcrumb_window" --oneline     # 哪些 commit 加入或刪掉這段字
```

### 暫時收起改到一半的東西：`git stash`
```bash
git stash push -u -m "雲台改到一半"   # 連新檔一起收起來
git stash list
git stash pop                         # 拿回來
```

### 同時打開兩個版本：`git worktree`
`~/program/laser-stable/` 是 `main` 的獨立資料夾（共用同一份歷史）。展示穩定版、
或和開發版並排比較時用它，不必切換分支。

```bash
git worktree list
cd ~/program/laser-stable && git pull   # 更新穩定版
git worktree add ../laser-task feature/task-layer   # 另開一個工作目錄
git worktree remove ../laser-task                   # 用完刪掉（不影響分支）
```

同一個分支只能在一個 worktree 打開。讓 Codex 和 Claude Code 在不同 worktree 工作，可以避免互相改到同一份檔案。

### 找出哪一次修改造成問題：`git bisect`
```bash
git bisect start HEAD baseline-2026-11-18      # 壞的、好的
git bisect run sh -c "cd pi_rover && python3 -m unittest discover -p 'test_*.py'"
git bisect reset
```

## 六、自動測試（GitHub Actions）

每次 push 或開 PR，GitHub 會自動跑 `pi_rover/` 的單元測試（`.github/workflows/tests.yml`），
不需要開車。結果看：GitHub repo 的 **Actions** 分頁，或 `gh run list`。
本機先跑一次：

```bash
cd pi_rover && ../.venv/bin/python -m unittest discover -p 'test_*.py'
```

## 七、待辦事項（GitHub Issues）

```bash
gh issue list                    # 看待辦
gh issue view 3                  # 看某一條
gh issue create --title "…" --label 雲台
gh issue close 3 --comment "已由 <commit> 解決"
```

commit 內文寫 `Fixes #3`，push 到 `main` 時會自動關閉該 Issue。
開新對話時可以直接說「看一下 Issue #3 接著做」。

## 八、在 VS Code 閱讀版本變化

已安裝 **Git Graph** 與 **GitLens**，不用另外裝。

| 想看什麼 | 怎麼做 |
|---|---|
| 整條時間線、分支、tag | 左下狀態列點 **Git Graph**，或 `Cmd+Shift+P` → `Git Graph: View Git Graph`。點任一列看改了哪些檔案，點檔案看差異 |
| 某個檔案的歷史 | 在檔案上按右鍵 → **Open Timeline**（左側檔案總管下方的「時間軸」） |
| 這一行是誰、哪天、哪筆 commit 改的 | GitLens 會在游標所在行尾顯示；滑鼠移上去看完整說明 |
| 兩個版本比較 | Git Graph 按住 `Cmd` 點兩列 → 比較；或 GitLens 側欄 **Search & Compare** |
| 中文版本說明 | 直接開 [研究日誌](CHANGELOG.md)，用 Markdown 預覽（`Cmd+Shift+V`） |

Git Graph 列表上的標題是英文（舊）與中文（新）混合；舊的中文說明看研究日誌。
