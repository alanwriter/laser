"""Closed-loop F2 aiming with a fixed camera: move the laser dot onto the green X.

Mac measures each upright video (X as in track_f2, dot as white core or red blob); F2 keeps both servos
held (pi_rover/f2_hold_worker.py) and releases them when the run ends.
Limits: pan 20-160, tilt 20-90, at most 5 degrees per command.
"""

import argparse
import json
import subprocess
import time
from datetime import datetime
from pathlib import Path

import numpy as np

import cv2

from mission_demo import has_x_pattern
from track_f2 import read_frames

WORKER = Path(__file__).parent / "pi_rover" / "f2_hold_worker.py"
LIMITS = {12: (20.0, 160.0), 13: (20.0, 90.0)}


def find_x(frame):
    """Centroid and bbox of the single X-shaped green blob (as in track_f2)."""
    b, g, r = cv2.split(frame.astype(np.int16))
    # relaxed 2026-12-17: backlit print at -3 EV is only about G 55, G-B 12
    green = np.uint8((g > 40) & (g - r > 10) & (g - b > 10))
    n, labels, stats, centers = cv2.connectedComponentsWithStats(green)
    found = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < 3000:
            continue
        mask = np.uint8(labels[y:y+h, x:x+w] == i) * 255
        rect = cv2.minAreaRect(cv2.findNonZero(mask))
        if min(rect[1]) < 0.45 * max(rect[1]):
            continue
        corners = np.float32([[0, 0], [99, 0], [99, 99], [0, 99]])
        warp = cv2.getPerspectiveTransform(cv2.boxPoints(rect), corners)
        if has_x_pattern(cv2.warpPerspective(mask, warp, (100, 100))):
            found.append((centers[i], (x, y, w, h)))
    return found[0] if len(found) == 1 else None


def find_dot(frame, box, prev=None):
    """Laser dot near the X: a white core with a red halo (on paper) or a red
    blob (on the green print).  Nearest to the previous dot when ambiguous."""
    b, g, r = cv2.split(frame.astype(np.int16))
    redness = r - np.maximum(b, g)
    x, y, w, h = box
    m = 60 if prev is not None else 25
    cands = []
    for mask, hi, halo in ((np.uint8((r > 220) & (b > 170) & (g > 170)), 100, True),
                           (np.uint8((redness > 35) & (r > 110)), 200, False)):
        n, _, stats, centers = cv2.connectedComponentsWithStats(mask)
        for i in range(1, n):
            u, v = np.rint(centers[i]).astype(int)
            if not (x - m <= u <= x + w + m and y - m <= v <= y + h + m and 3 <= stats[i, 4] < hi):
                continue
            if min(u, v, frame.shape[1] - u, frame.shape[0] - v) < 9:
                continue
            if halo and np.count_nonzero(redness[v-5:v+6, u-5:u+6] > 14) < 5:
                continue
            cands.append(centers[i])
    # merge core and halo detections of the same dot
    merged = []
    for c in cands:
        if all(np.linalg.norm(c - o) > 8 for o in merged):
            merged.append(c)
    if prev is not None:
        merged = [c for c in merged if np.linalg.norm(c - prev) < 120]
        merged.sort(key=lambda c: np.linalg.norm(c - prev))
        return merged[0] if merged else None
    return merged[0] if len(merged) == 1 else None


def observe(folder, prev=None):
    folder.mkdir(parents=True)
    data = subprocess.check_output([
        "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "pi-follower2",
        "timeout 9s rpicam-vid -n --rotation 180 --width 1296 --height 972 --framerate 8 "
        "--codec mjpeg --quality 96 --ev -3 --verbose 0 -t 2000 -o -"], timeout=16)
    (folder / "video.mjpeg").write_bytes(data)
    rows = []
    for frame in list(read_frames(data))[-5:]:
        xs = find_x(frame)
        if xs is None:
            continue
        dot = find_dot(frame, xs[1], prev)
        if dot is not None:
            rows.append(np.concatenate((xs[0], dot)))
    (folder / "xy.json").write_text(json.dumps([r.round(2).tolist() for r in rows]))
    if len(rows) < 3:
        raise RuntimeError(f"看不清 X 或紅點（最後 5 幀只有 {len(rows)} 幀可用）")
    return np.median(np.array(rows), axis=0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pan", type=float, required=True, help="last commanded pan")
    parser.add_argument("--tilt", type=float, required=True, help="last commanded tilt")
    parser.add_argument("--probe", type=float, default=4.0)
    parser.add_argument("--tolerance", type=float, default=12.0, help="pixels at 1296x972")
    parser.add_argument("--iterations", type=int, default=8)
    parser.add_argument("--dot", help="approximate starting dot pixel x,y")
    parser.add_argument("--jacobian", help="known px/deg: pan_x,pan_y,tilt_x,tilt_y (skips probes)")
    args = parser.parse_args()
    folder = Path("recordings/2026-12-17-f2-aim") / datetime.now().strftime("loop.%H%M%S")
    folder.mkdir(parents=True)
    pose = {12: args.pan, 13: args.tilt}
    t0 = time.monotonic()

    def log(**event):
        event["t"] = round(time.monotonic() - t0, 2)
        line = json.dumps(event, ensure_ascii=False)
        print(line, flush=True)
        with (folder / "log.jsonl").open("a") as f:
            print(line, file=f)

    subprocess.run(["ssh", "-o", "BatchMode=yes", "pi-follower2", "cat > /tmp/f2_worker.py"],
                   input=WORKER.read_bytes(), check=True, timeout=15)
    worker = subprocess.Popen(
        ["ssh", "-o", "BatchMode=yes", "pi-follower2", "python3 -u /tmp/f2_worker.py"],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    if not worker.stdout.readline().startswith("READY"):
        raise RuntimeError("worker not ready")

    def command(pin, target):
        lo, hi = LIMITS[pin]
        target = min(max(target, lo), hi)
        while abs(target - pose[pin]) >= 1:
            nxt = round(pose[pin] + max(-5, min(5, target - pose[pin])))
            worker.stdin.write(f"{pin} {nxt}\n")
            worker.stdin.flush()
            reply = worker.stdout.readline().split()
            if not reply or reply[0] != "held" or int(reply[1]) != pin:
                raise RuntimeError(f"worker reply {reply}")
            pose[pin] = nxt
        time.sleep(0.4)
        log(event="pose", pan=pose[12], tilt=pose[13])

    n = 0
    prev = np.array([float(v) for v in args.dot.split(",")]) if args.dot else None

    def look(tag):
        nonlocal n, prev
        n += 1
        v = observe(folder / f"{n:02d}_{tag}", prev)
        prev = v[2:]
        log(event="look", tag=tag, x=v[:2].round(1).tolist(), dot=v[2:].round(1).tolist(),
            gap=round(float(np.linalg.norm(v[:2] - v[2:])), 1))
        return v

    try:
        v0 = look("start")
        if args.jacobian:
            ax, ay, bx, by = (float(v) for v in args.jacobian.split(","))
            a, b, v2 = np.array([ax, ay]), np.array([bx, by]), v0
        else:
            command(12, pose[12] + args.probe)
            v1 = look("probe_pan")
            command(13, pose[13] - args.probe)
            v2 = look("probe_tilt")
            a = (v1[2:] - v0[2:]) / args.probe
            b = (v2[2:] - v1[2:]) / -args.probe
        log(event="jacobian", pan_px_per_deg=a.round(2).tolist(), tilt_px_per_deg=b.round(2).tolist())
        if np.linalg.norm(a) < 2 and np.linalg.norm(b) < 2:
            log(event="stop", reason="雲台兩軸都沒有反應")
            return 2
        J = np.column_stack([a, b])
        v, best = v2, None
        for i in range(args.iterations):
            e = v[:2] - v[2:]
            err = float(np.linalg.norm(e))
            if best is None or err < best[0]:
                best = (err, dict(pose))
            if err <= args.tolerance:
                log(event="done", px=round(err, 1), pan=pose[12], tilt=pose[13])
                return 0
            # Least squares; drop an axis that does not respond.
            cols = [k for k, c in enumerate((a, b)) if np.linalg.norm(c) >= 2]
            step = np.zeros(2)
            step[cols] = np.linalg.lstsq(J[:, cols], e, rcond=None)[0]
            step = np.clip(0.7 * step, -6, 6)
            log(event="step", i=i, err=round(err, 1), dpan=round(step[0], 2), dtilt=round(step[1], 2))
            if np.abs(step).max() < 1:
                log(event="stop", reason="所需修正小於舵機 1° 解析度")
                break
            command(12, pose[12] + step[0])
            command(13, pose[13] + step[1])
            v = look(f"iter{i}")
        log(event="unfinished", best_px=round(best[0], 1), best_pose=best[1])
        return 1
    except (RuntimeError, subprocess.SubprocessError) as exc:
        log(event="stop", reason=str(exc))
        return 2
    finally:
        worker.stdin.close()
        worker.wait(timeout=10)
        log(event="released", pan=pose[12], tilt=pose[13])


if __name__ == "__main__":
    raise SystemExit(main())
