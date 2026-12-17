"""Replay one fixed-marker observation task locally without camera, network or actuators."""

from __future__ import annotations

import argparse
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from vision_pointer import find_green_x, green_mask


# Same HSV limits and minimum area as vision_pointer.py at the demo resolution.
GREEN = argparse.Namespace(green_hue_low=25, green_hue_high=95, min_green_area=1200)


def report(frame: np.ndarray) -> float:
    """Follower only reports the fraction of its view occupied by a green candidate."""
    mask = green_mask(frame, GREEN)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    area = max(map(cv2.contourArea, contours), default=0)
    return area / mask.size if area >= GREEN.min_green_area else 0.0


def verify(frame: np.ndarray) -> bool:
    """Leader checks for both diagonals and gaps at the edges of an upright X."""
    candidate = find_green_x(frame, GREEN)
    if candidate is None:
        return False
    x, y, w, h = candidate.bbox
    if not 0.5 <= w / h <= 2:
        return False
    mask = green_mask(frame, GREEN)[y:y+h, x:x+w]
    return has_x_pattern(mask)


def has_x_pattern(mask):
    cells = cv2.resize(mask, (5, 5), interpolation=cv2.INTER_AREA) / 255
    arms = cells[[1, 1, 2, 3, 3], [1, 3, 2, 1, 3]]
    gaps = cells[[0, 2, 2, 4], [2, 0, 4, 2]]
    return bool(arms.min() > 0.35 and gaps.max() < 0.3)


def run(leader, previews, capture, log=print):
    """One attempt per available follower. Only a verified second frame completes the task."""
    start = perf_counter()
    if not verify(leader):
        log("Leader 未確認綠色 X，未建立任務")
        return "NO_TARGET", []
    log("Leader 發現綠色 X，詢問 F1、F2")
    scores = {name: report(frame) for name, frame in previews.items()}
    return dispatch(scores, capture, log, start)


def dispatch(scores, capture, log, start, check=verify):
    for name, score in scores.items():
        log(f"{name} 回報綠色候選區占畫面 {score:.2%}" if score else f"{name} 回報無候選區")

    attempts = []
    for name in sorted(scores, key=scores.get, reverse=True):
        if not scores[name]:
            continue
        if attempts:
            log(f"Leader 改派 {name} 拍攝確認照")
        else:
            log(f"Leader 指派 {name} 拍攝確認照")
        attempts.append(name)
        evidence = capture(name)
        if evidence is None:
            log(f"{name} 未回傳確認照")
        else:
            log(f"{name} 回傳確認照")
            if check(evidence):
                elapsed_ms = (perf_counter() - start) * 1000
                log(f"Leader 確認 {name} 照片有綠色 X，完成（流程耗時 {elapsed_ms:.2f} ms）")
                return "DONE", attempts
            log("Leader 未能驗證 X 形，退回")
    log("Leader 無其他可派車輛，任務未完成")
    return "FAILED", attempts


def fixture(shape="x", radius=60):
    frame = np.full((480, 640, 3), 245, dtype=np.uint8)
    if shape == "x":
        cv2.drawMarker(frame, (320, 240), (0, 160, 0), cv2.MARKER_TILTED_CROSS,
                       2 * radius, 18)
    elif shape == "square":
        cv2.rectangle(frame, (260, 180), (380, 300), (0, 160, 0), -1)
    return frame


def main():
    parser = argparse.ArgumentParser(description="三車靜態觀察任務，預設用合成畫面示範改派")
    parser.add_argument("--photos", type=Path, help="回放 leader.jpg、f1.jpg、f2.jpg、f1_after.jpg、f2_after.jpg")
    args = parser.parse_args()
    if args.photos:
        print("離線照片重播｜不連車")

        def read(name):
            path = args.photos / f"{name}.jpg"
            frame = cv2.imread(str(path))
            if frame is None:
                parser.error(f"無法讀取 {path}")
            return frame

        leader = read("leader")
        previews = {"F1": read("f1"), "F2": read("f2")}

        def capture(name):
            return read(name.lower() + "_after")
    else:
        print("離線合成畫面｜不連車")
        leader = fixture()
        previews = {"F1": fixture(radius=45), "F2": fixture(radius=75)}

        def capture(name):
            return fixture("square" if name == "F2" else "x")

    status, attempts = run(leader, previews, capture)
    print(f"{status} ｜派遣 {len(attempts)} 次，改派 {max(0, len(attempts) - 1)} 次")
    return 0 if status == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
