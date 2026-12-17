"""Static observation: simulated Leader and F1 on Mac, real F2 over SSH."""

import argparse
import json
from pathlib import Path
import subprocess
import time
from datetime import datetime, timezone

import cv2
import numpy as np

from mission_demo import dispatch, fixture, has_x_pattern, verify
from pi_rover.f2_observe import candidate


def request(mode):
    worker = Path(__file__).with_name("pi_rover") / "f2_observe.py"
    return subprocess.check_output(
        ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "pi-follower2",
         "python3", "-", mode],
        input=worker.read_bytes(), timeout=18,
    )


def check_photo(frame):
    """Test the green components in their own orientations, ignoring dark background."""
    b, g, r = cv2.split(frame.astype(np.int16))
    mask = ((g >= 105) & (g - r >= 8) & (g - b >= 22)).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < 1200:
            continue
        component = np.uint8(labels == label) * 255
        rect = cv2.minAreaRect(cv2.findNonZero(component))
        w, h = rect[1]
        if min(w, h) < 0.5 * max(w, h):
            continue
        corners = np.float32([[0, 0], [99, 0], [99, 99], [0, 99]])
        transform = cv2.getPerspectiveTransform(cv2.boxPoints(rect), corners)
        if has_x_pattern(cv2.warpPerspective(component, transform, (100, 100))):
            return True
    return False


def main():
    parser = argparse.ArgumentParser(description="F2 實拍，Leader 與 F1 模擬")
    parser.add_argument("--pause", action="store_true", help="派給 F2 後等 Enter 再拍確認照")
    args = parser.parse_args()
    folder = Path("recordings") / "f2-observation" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    folder.mkdir(parents=True)
    print(folder)
    start = time.perf_counter()

    def log(message):
        line = f"{time.perf_counter() - start:7.3f} s  {message}"
        print(line, flush=True)
        with (folder / "events.txt").open("a", encoding="utf-8") as stream:
            print(line, file=stream)

    def capture(name):
        if name == "F1":
            return fixture(radius=24)
        if args.pause:
            input("準備拍攝 F2 確認照，按 Enter 繼續")
        data = request("confirm")
        frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError("F2 確認照解碼失敗")
        (folder / "f2_after.jpg").write_bytes(data)
        return frame

    log("靜態觀察｜Leader、F1 合成影像，F2 真實相機")
    if not verify(fixture()):
        raise ValueError("Leader 模擬標記驗證失敗")
    log("Leader 發現模擬 X，詢問 F1 和 F2")
    f1 = candidate(cv2.imencode(".bmp", fixture(radius=24))[1].tobytes())
    try:
        f2 = json.loads(request("report"))["area_fraction"]
        if not 0 <= f2 <= 1:
            raise ValueError("F2 面積超出範圍")
        status, attempts = dispatch({"F1": f1, "F2": f2}, capture, log, start, check_photo)
    except (KeyboardInterrupt, EOFError):
        log("ABORTED 操作中止，不計為任務失敗")
        return 130
    except (subprocess.SubprocessError, ValueError, KeyError, OSError) as exc:
        log(f"ERROR 通訊或影像讀取異常，停止本輪：{exc}")
        return 2
    log(f"{status} ｜派遣順序 {attempts}")
    return 0 if status == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
