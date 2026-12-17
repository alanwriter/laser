"""Measure the printed green X and red spot in upright F2 video. No GPIO access."""

import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

from mission_demo import has_x_pattern


def measure(frame):
    b, g, r = cv2.split(frame.astype(np.int16))
    green = np.uint8((g > 48) & (g - r > 14) & (g - b > 23))
    n, labels, stats, centers = cv2.connectedComponentsWithStats(green)
    targets = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < 3000 or x < 20 or y < 20 or x+w >= frame.shape[1]-20 or y+h >= frame.shape[0]-20:
            continue
        mask = np.uint8(labels[y:y+h, x:x+w] == i) * 255
        rect = cv2.minAreaRect(cv2.findNonZero(mask))
        # The oblique paper projects to a rectangle with aspect ratio around 0.49.
        if min(rect[1]) < 0.45 * max(rect[1]):
            continue
        corners = np.float32([[0, 0], [99, 0], [99, 99], [0, 99]])
        warp = cv2.getPerspectiveTransform(cv2.boxPoints(rect), corners)
        if has_x_pattern(cv2.warpPerspective(mask, warp, (100, 100))):
            targets.append((centers[i], x, y, w, h))
    if len(targets) != 1:
        return None
    center, x, y, w, h = targets[0]
    # The white core can overlap an arm. Require a red halo to reject specular highlights.
    bright = np.uint8((r > 220) & (b > 170) & (g > 170))
    red = r - np.maximum(b, g)
    n, _, stats, centers = cv2.connectedComponentsWithStats(bright)
    dots = []
    for i in range(1, n):
        u, v = np.rint(centers[i]).astype(int)
        if not (x-18 <= u <= x+w+18 and y-18 <= v <= y+h+18 and 3 <= stats[i, 4] < 100):
            continue
        if min(u, v, frame.shape[1]-u, frame.shape[0]-v) < 9:
            continue
        if np.count_nonzero(red[v-5:v+6, u-5:u+6] > 14) >= 5:
            dots.append(centers[i])
    if len(dots) != 1:
        return None
    return np.concatenate((center, dots[0])).round(2).tolist()


def read_frames(data):
    for raw in data.split(b"\xff\xd9"):
        if raw:
            yield cv2.imdecode(np.frombuffer(raw + b"\xff\xd9", np.uint8), cv2.IMREAD_COLOR)


def observe(folder):
    folder.mkdir(parents=True, exist_ok=False)
    data = subprocess.check_output([
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "pi-follower2",
        'test "$(hostname)" = pi-follower2 && timeout 9s rpicam-vid -n --rotation 180 '
        '--width 1296 --height 972 --framerate 8 --codec mjpeg --quality 96 --ev -3 '
        '--verbose 0 -t 2500 -o -',
    ], timeout=16)
    (folder / "video.mjpeg").write_bytes(data)
    rows = [measure(f) for f in read_frames(data)]
    (folder / "xy.json").write_text(json.dumps(rows))
    if len(rows) < 5 or any(row is None for row in rows[-5:]):
        raise RuntimeError("Missing or ambiguous observations")
    sample = np.array(rows[-5:])
    if np.ptp(sample, axis=0).max() > 5:
        raise RuntimeError("Unstable observations")
    (folder / "preview.jpg").write_bytes(data.split(b"\xff\xd9")[-2] + b"\xff\xd9")
    values = np.median(sample, axis=0)
    print(folder, len(rows), values, "gap px", round(np.linalg.norm(values[:2] - values[2:]), 2), flush=True)
    return values


if __name__ == "__main__":
    observe(Path(sys.argv[1]))
