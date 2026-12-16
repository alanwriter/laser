#!/usr/bin/env python3
"""從 git log 產生 docs/CHANGELOG.md（中文研究日誌）。

- 2026-12-15 起的 commit 標題格式為「YYYY-MM-DD 類別：做了什麼」，直接取用。
- 舊的英文 commit 用 docs/changelog_titles.tsv 的中文對照；沒有對照的會標示「（待翻譯）」。
- 標題為「YYYY-MM-DD 文件：更新研究日誌」的 commit 不列出（避免每次更新日誌又多一筆）。

用法：python3 tools/changelog.py          # 重寫 docs/CHANGELOG.md
      python3 tools/changelog.py --check  # 只檢查是否需要更新，需要時回傳 1
"""

from __future__ import annotations

import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
TSV = REPO / "docs" / "changelog_titles.tsv"
OUT = REPO / "docs" / "CHANGELOG.md"
NEW_STYLE = re.compile(r"^(\d{4}-\d{2}-\d{2}) (\S+?)：(.+)$")
SKIP = re.compile(r"^\d{4}-\d{2}-\d{2} 文件：更新研究日誌")

HEADER = """# 研究日誌（版本變化）

> 本檔由 `python3 tools/changelog.py` 自動產生，**不要手動編輯**。
> 舊英文 commit 的中文說明改 `docs/changelog_titles.tsv`；新的 commit 直接用中文標題。

每一筆 Git commit 都列在這裡，**新的在上面**。格式是「日期 → 做了什麼 → commit 編號」。
舊 commit 的英文標題保留不改（文件與車上部署紀錄都引用這些編號）；
2026-12-15 起的 commit 標題改用中文，格式見 [版本管理指南](GIT_GUIDE.md)。

- 看某筆 commit 改了什麼：`git show <編號>`，或在 VS Code 的 Git Graph 點那一列。
- 🏷️ 表示有版本標籤（tag），可以用 `git checkout <標籤>` 回到當時的程式。
- 類別：**實驗**（實車跑過）、**分析**（離線計算／影片對照）、**程式**（Pi 程式）、**韌體**（Nano）、
  **部署**（燒錄／複製到車上）、**文件**、**設定**。
"""


def load_tsv() -> tuple[dict[str, str], dict[str, tuple[str, str]]]:
    titles: dict[str, str] = {}
    commits: dict[str, tuple[str, str]] = {}
    for line in TSV.read_text(encoding="utf-8").splitlines():
        if not line or line.startswith("#"):
            continue
        parts = line.split("\t")
        if parts[0] == "date":
            titles[parts[1]] = parts[2]
        elif parts[0] == "commit":
            commits[parts[1]] = (parts[2], parts[3])
    return titles, commits


def git_log() -> list[tuple[str, str, list[str], str]]:
    out = subprocess.run(
        ["git", "-C", str(REPO), "log", "--branches", "--tags", "--remotes",
         "--date=format:%Y-%m-%d", "--format=%h%x09%ad%x09%D%x09%s"],
        check=True, capture_output=True, text=True,
    ).stdout
    entries = []
    for line in out.splitlines():
        short, date, refs, subject = line.split("\t", 3)
        tags = [r.strip()[5:] for r in refs.split(",") if r.strip().startswith("tag: ")]
        entries.append((short, date, tags, subject))
    return entries


def render() -> str:
    titles, translations = load_tsv()
    by_date: dict[str, list[str]] = defaultdict(list)
    for short, date, tags, subject in git_log():
        if SKIP.match(subject):
            continue
        m = NEW_STYLE.match(subject)
        if m:
            date, category, text = m.groups()
        elif short[:7] in translations:
            category, text = translations[short[:7]]
        else:
            category, text = "（待翻譯）", subject
        tag_text = "".join(f" 🏷️ `{t}`" for t in tags)
        by_date[date].append(f"| `{short[:7]}`{tag_text} | {category} | {text} |")

    parts = [HEADER]
    for date in sorted(by_date, reverse=True):
        title = titles.get(date, "")
        parts.append(f"\n## {date}{'　' + title if title else ''}\n")
        parts.append("| commit | 類別 | 做了什麼 |\n|---|---|---|")
        parts.extend(by_date[date])
    return "\n".join(parts) + "\n"


def main() -> int:
    text = render()
    if "--check" in sys.argv:
        current = OUT.read_text(encoding="utf-8") if OUT.exists() else ""
        if current != text:
            print("docs/CHANGELOG.md 需要更新：執行 python3 tools/changelog.py")
            return 1
        print("docs/CHANGELOG.md 已是最新")
        return 0
    OUT.write_text(text, encoding="utf-8")
    print(f"已更新 {OUT.relative_to(REPO)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
