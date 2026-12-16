#!/usr/bin/env bash
# 唯讀盤點三台車的 Pi：硬體、系統、執行中程序、~/pi_rover/ 程式與 Git 版本比對。
# 不送任何命令給 Nano，不改任何檔案。
# 用法：tools/rover_inventory.sh [要比對的 git 版本，預設 HEAD] [主機…]
#   例：tools/rover_inventory.sh 7d1ea22
#       tools/rover_inventory.sh HEAD pi-follower2
set -u
REV="${1:-HEAD}"; shift || true
HOSTS=("$@"); [ ${#HOSTS[@]} -eq 0 ] && HOSTS=(pi-leader pi-follower1 pi-follower2)
REPO="$(cd "$(dirname "$0")/.." && pwd)"

echo "# 盤點時間：$(date '+%Y-%m-%d %H:%M %Z')；比對 Git 版本：$REV ($(git -C "$REPO" rev-parse --short "$REV"))"
for h in "${HOSTS[@]}"; do
  echo; echo "## $h"
  out=$(ssh -o ConnectTimeout=8 -o BatchMode=yes "$h" 'LC_ALL=C bash -s' 2>/dev/null <<'REMOTE'
echo "model: $(tr -d '\0' </proc/device-tree/model)"
echo "os: $(. /etc/os-release; echo "$PRETTY_NAME") / $(uname -r) / $(python3 --version 2>&1)"
echo "uptime: $(uptime -p)"
echo "throttled: $(vcgencmd get_throttled 2>/dev/null)"
echo "serial-by-id:"; ls /dev/serial/by-id/ 2>/dev/null | sed 's/^/  /'
echo "python-processes:"; pgrep -af python | grep -v pgrep | sed 's/^/  /'
echo "pi_rover-version: $(grep -ho '[A-Z_]*VERSION *= *"[^"]*"' ~/pi_rover/*.py 2>/dev/null | sort -u | tr '\n' ' ')"
echo "files:"; cd ~/pi_rover 2>/dev/null && sha256sum *.py | sed 's/^/  /'
REMOTE
)
  if [ -z "$out" ]; then echo "（連不上：未開機或不在網路上）"; continue; fi
  echo "$out" | sed -n '/^files:/q;p'
  echo "files（與 $REV 比對）:"
  echo "$out" | sed -n '/^files:/,$p' | tail -n +2 | while read -r sha name; do
    if git -C "$REPO" cat-file -e "$REV:pi_rover/$name" 2>/dev/null; then
      ref=$(git -C "$REPO" show "$REV:pi_rover/$name" | shasum -a 256 | cut -d' ' -f1)
      [ "$ref" = "$sha" ] && mark="相同" || mark="不同"
    else mark="Git 沒有此檔"; fi
    printf '  %-36s %s  %s\n' "$name" "${sha:0:12}" "$mark"
  done
done
