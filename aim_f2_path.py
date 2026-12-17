"""F2 laser aiming run for the report, started from the paper's top-left corner.

Phase "start": bring the dot to the paper's top-left corner (inset 15 px) only to
set the starting pose.  Phase "aim": the ordinary X-center compass search from
there, unchanged (no waypoints, no special path).  Fixed camera, servos held
with hardware PWM.

Outputs in recordings/2026-12-17-f2-aim/path.HHMMSS/:
  video.mjpeg (raw stream), path.mp4 (annotated), path.jpg, results.json, log.jsonl
"""

import argparse
import json
import subprocess
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from aim_f2_loop import WORKER, find_x
from aim_f2_map import Stream, candidates
from track_f2 import read_frames


def find_paper(frame, x):
    """Paper outline (convex hull) and its left-edge corners in the upright image.

    Paper at -3 EV is grey (min channel > 110), the ceiling light is excluded by
    the upper bound.  The green X pixels are added so the paper stays one blob.
    """
    b, g, r = cv2.split(frame.astype(np.int16))
    mx = np.maximum(np.maximum(b, g), r)
    mn = np.minimum(np.minimum(b, g), r)
    mask = np.uint8((mn > 110) & (mx < 200) & (mx - mn < 40)) * 255
    left, top, w, h = x[1]
    green = np.uint8((g > 40) & (g - r > 10) & (g - b > 10)) * 255
    mask[top:top + h, left:left + w] |= green[top:top + h, left:left + w]
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((11, 11), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    cx, cy = np.int32(x[0])
    i = labels[cy, cx]
    if i == 0:
        raise RuntimeError("找不到白紙")
    contours, _ = cv2.findContours(np.uint8(labels == i) * 255, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    hull = cv2.convexHull(max(contours, key=cv2.contourArea))
    quad = cv2.approxPolyDP(hull, 0.03 * cv2.arcLength(hull, True), True).reshape(-1, 2)
    edge = sorted((p for p in quad if p[0] < quad[:, 0].min() + 60), key=lambda p: p[1])
    if len(edge) < 2:
        raise RuntimeError("白紙左邊緣只找到一個角")
    return quad, np.float64(edge[0]), np.float64(edge[-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--start", default="114,92", help="pan,tilt")
    ap.add_argument("--inset", type=float, default=15.0, help="pixels into the paper")
    ap.add_argument("--tolerance", type=float, default=8.0, help="aim phase, pixels")
    ap.add_argument("--start-tolerance", type=float, default=30.0, help="start corner is approximate")
    ap.add_argument("--trials", type=int, default=25, help="per waypoint")
    ap.add_argument("--dwell", type=float, default=2.0)
    ap.add_argument("--from-below", type=float, default=5.0)
    args = ap.parse_args()
    folder = Path("recordings/2026-12-17-f2-aim") / datetime.now().strftime("path.%H%M%S")
    folder.mkdir(parents=True)
    t0 = time.monotonic()
    events, track = [], []

    def log(**event):
        event["t"] = round(time.monotonic() - t0, 2)
        events.append(event)
        line = json.dumps(event, ensure_ascii=False, default=float)
        print(line, flush=True)
        with (folder / "log.jsonl").open("a") as f:
            print(line, file=f)

    subprocess.run(["ssh", "pi-follower2", "cat > /tmp/f2_hold_worker.py"],
                   input=WORKER.read_bytes(), check=True, timeout=15)
    worker = subprocess.Popen(["ssh", "pi-follower2", "python3 -u /tmp/f2_hold_worker.py"],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    if not worker.stdout.readline().startswith("READY"):
        raise RuntimeError("worker not ready")
    cam = Stream(record=folder / "video.mjpeg")
    pose = [None, None]
    static = np.zeros((0, 2))
    expect = None

    def send(pin, a):
        worker.stdin.write(f"{pin} {a:.2f}\n")
        worker.stdin.flush()
        if not worker.stdout.readline().startswith("held"):
            raise RuntimeError("worker error")

    def go(pan, tilt, settle=0.5):
        for i, (pin, a) in enumerate(((12, pan), (13, tilt))):
            a = float(np.clip(a, 20, 160))
            if pose[i] != a:
                if args.from_below and (pose[i] is None or a < pose[i]):
                    send(pin, max(20.0, a - args.from_below))
                    time.sleep(0.15)
                send(pin, a)
                pose[i] = a
        time.sleep(settle)

    def measure(radius=80):
        nonlocal expect
        dots = []
        for _ in range(3):
            _, f = cam.frame(skip=2)
            seen = [np.array(c[:2]) for c in candidates(f)
                    if len(static) == 0 or np.hypot(*(static - c[:2]).T).min() >= 6]
            if expect is not None:
                seen = [c for c in seen if np.linalg.norm(c - expect) < radius]
            if len(seen) == 1 or (seen and expect is not None):
                ref = expect if expect is not None else seen[0]
                dots.append(min(seen, key=lambda c: np.linalg.norm(c - ref)))
        if len(dots) < 2:
            return None
        dot = np.median(dots, axis=0)
        expect = dot
        track.append((time.monotonic() - t0, float(dot[0]), float(dot[1])))
        return dot

    def reach(k, target, size, tol):
        """Compass search.  Every pose where the dot was seen is remembered; at
        the end go to the closest one, and if the dot has shot off (not seen),
        fall back to the next closest seen pose."""
        nonlocal expect
        dot = measure(radius=200)
        if dot is None:
            raise RuntimeError("看不到紅點")
        best = [list(pose), float(np.linalg.norm(target - dot)), dot]
        seen = [list(best)]
        moves = [(1, 0), (-1, 0), (0, 1), (0, -1)]
        last_good, trials = 0, 0
        while best[1] > tol and size >= 0.5 and trials < args.trials:
            improved = False
            for m in [last_good] + [j for j in range(4) if j != last_good]:
                trials += 1
                go(best[0][0] + moves[m][0] * size, best[0][1] + moves[m][1] * size)
                d = measure()
                err = float("inf") if d is None else float(np.linalg.norm(target - d))
                if d is not None:
                    seen.append([list(pose), err, d])
                if err < best[1] - 1:
                    best, last_good, improved = [list(pose), err, d], m, True
                    break
                expect = best[2]
                go(*best[0])
                d = measure()
                if d is not None:
                    best[1], best[2] = float(np.linalg.norm(target - d)), d
                    seen.append([list(pose), best[1], d])
                if trials >= args.trials:
                    break
            if not improved:
                size /= 2
        for cand in sorted(seen, key=lambda c: c[1])[:3]:
            expect = cand[2]
            go(*cand[0])
            d = measure(radius=120)
            if d is not None:
                best = [list(pose), float(np.linalg.norm(target - d)), d]
                break
        else:
            raise RuntimeError(f"{k}: 回到看得到紅點的姿態後仍看不到")
        log(event="waypoint", k=k, target=target.round(1).tolist(), dot=best[2].round(1).tolist(),
            err=round(best[1], 1), pan=best[0][0], tilt=best[0][1], trials=trials,
            reached=best[1] <= tol)
        time.sleep(args.dwell)
        return best

    results, quad, targets = [], None, []
    status = 1
    try:
        _, f = cam.frame(skip=5, timeout=10)
        start = [float(v) for v in args.start.split(",")]
        views = []
        for dp in (-3.0, 3.0, 0.0):
            go(start[0] + dp, start[1], settle=0.6)
            _, f = cam.frame(skip=3)
            views.append(np.array([c[:2] for c in candidates(f)]).reshape(-1, 2))
        fresh = [c for c in views[0]
                 if all(len(v) and np.hypot(*(v - c).T).min() < 4 for v in views[1:])]
        static = np.array(fresh).reshape(-1, 2)
        x = find_x(f)
        if x is None:
            raise RuntimeError("看不到 X")
        quad, tl, bl = find_paper(f, x)
        expect = np.array(x[0])  # the dot starts somewhere near the X (first look only)
        cv2.imwrite(str(folder / "start.jpg"), f)
        center = quad.mean(axis=0)
        inset = [p + args.inset * (center - p) / np.linalg.norm(center - p) for p in (tl, bl)]
        log(event="plan", paper=quad.tolist(), top_left=tl.tolist(), start_target=inset[0].tolist(),
            static=len(static))
        targets = [inset[0]]
        best = reach("start", inset[0], 4.0, args.start_tolerance)
        results.append({"phase": "start", "target": inset[0].tolist(), "dot": best[2].tolist(),
                        "err_px": best[1], "pan": best[0][0], "tilt": best[0][1]})
        # aim: X center measured now, same compass search as aim_f2_refine.py
        xs = [find_x(cam.frame(skip=2)[1]) for _ in range(3)]
        xs = [v[0] for v in xs if v is not None]
        if not xs:
            raise RuntimeError("看不到 X")
        xc = np.median(xs, axis=0)
        targets.append(xc)
        t_aim = time.monotonic() - t0
        log(event="aim_begin", x=xc.round(1).tolist())
        best = reach("aim", xc, 4.0, args.tolerance)
        results.append({"phase": "aim", "target": xc.tolist(), "dot": best[2].tolist(),
                        "err_px": best[1], "pan": best[0][0], "tilt": best[0][1],
                        "seconds": round(time.monotonic() - t0 - t_aim - args.dwell, 1)})
        status = 0 if results[-1]["err_px"] <= args.tolerance else 1
    except RuntimeError as exc:
        log(event="stop", reason=str(exc), pan=pose[0], tilt=pose[1])
        status = 2
    finally:
        cam.close()
        worker.stdin.close()
        worker.wait(timeout=10)
        log(event="released", pan=pose[0], tilt=pose[1])
    (folder / "results.json").write_text(json.dumps(
        {"targets": [t.tolist() for t in targets], "paper": None if quad is None else quad.tolist(),
         "results": results, "track": track}, ensure_ascii=False, indent=1, default=float))
    if quad is not None:
        render(folder, quad, targets, results, track, cam.stamps, t0, args.tolerance)
    return status


def render(folder, quad, targets, results, track, stamps, t0, tol):
    """path.jpg: start frame with paper, start/X targets and dot path; path.mp4: annotated video."""
    def overlay(img, upto=None, active=None):
        cv2.polylines(img, [np.int32(quad)], True, (255, 255, 0), 2)
        pts = [(x, y) for t, x, y in track if upto is None or t <= upto]
        if len(pts) > 1:
            cv2.polylines(img, [np.int32(pts)], False, (0, 165, 255), 2)
        for k, t in enumerate(targets):
            colour = (0, 255, 0) if k == active else (255, 255, 255)
            cv2.circle(img, np.int32(t), int(tol), colour, 2)
            label = "start" if k == 0 else "X"
            cv2.putText(img, label, np.int32(t) + (12, 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
        return img

    start = cv2.imread(str(folder / "start.jpg"))
    img = overlay(start.copy())
    for r in results:
        cv2.circle(img, np.int32(r["dot"]), 5, (0, 0, 255), -1)
    cv2.imwrite(str(folder / "path.jpg"), img)

    data = (folder / "video.mjpeg").read_bytes()
    frames = list(read_frames(data))
    if not frames:
        return
    times = [s - t0 for s in stamps][:len(frames)]
    done = [e for e in json.loads("[" + ",".join(
        (folder / "log.jsonl").read_text().splitlines()) + "]") if e["event"] == "waypoint"]
    h, w = frames[0].shape[:2]
    out = cv2.VideoWriter(str(folder / "path.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15, (w // 2, h // 2))
    for f, t in zip(frames, times):
        if f is None:
            continue
        active = sum(1 for e in done if e["t"] <= t)
        overlay(f, upto=t, active=min(active, len(targets) - 1))
        cv2.putText(f, f"t = {t:5.1f} s", (20, h - 25), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        out.write(cv2.resize(f, (w // 2, h // 2)))
    out.release()


if __name__ == "__main__":
    raise SystemExit(main())
