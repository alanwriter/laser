"""F2 laser: find the plane (paper) by a fast scan, then aim at the X center.

1. Plane scan: with both servos held (hardware PWM), sweep a pan x tilt grid.
   A pose is a hit when exactly one moving red dot lies on the paper; where the
   dot shoots off the paper there is no hit, so the outermost hits are the
   plane's boundary.  For each paper corner (from the fixed camera image) the
   hit whose dot lies closest to it gives that corner's servo angles.
2. Aim: a local affine fit (pixel -> angles) on the hits nearest the X center
   gives the first jump; the compass search of aim_f2_refine.py then refines
   until the dot is within the tolerance of the X center.

Outputs in recordings/2026-12-17-f2-aim/plane.HHMMSS/: video.mjpeg, plane.mp4,
plane.jpg, results.json, log.jsonl.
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
from aim_f2_path import find_paper
from track_f2 import read_frames


def grid(spec):
    lo, hi, step = (float(v) for v in spec.split(","))
    return np.arange(lo, hi + step / 2, step)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pan", default="100,148,4", help="scan start,stop,step")
    ap.add_argument("--tilt", default="68,92,4")
    ap.add_argument("--home", default="114,92", help="pose for static-spot check")
    ap.add_argument("--tolerance", type=float, default=8.0)
    ap.add_argument("--trials", type=int, default=30)
    ap.add_argument("--dwell", type=float, default=2.0)
    ap.add_argument("--from-below", type=float, default=5.0)
    args = ap.parse_args()
    folder = Path("recordings/2026-12-17-f2-aim") / datetime.now().strftime("plane.%H%M%S")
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
        """Approach each target from below to take up backlash."""
        for i, (pin, a) in enumerate(((12, pan), (13, tilt))):
            a = float(np.clip(a, 20, 160))
            if pose[i] != a:
                if args.from_below and (pose[i] is None or a < pose[i]):
                    send(pin, max(20.0, a - args.from_below))
                    time.sleep(0.15)
                send(pin, a)
                pose[i] = a
        time.sleep(settle)

    def moving(frame):
        return [np.array(c[:2]) for c in candidates(frame)
                if len(static) == 0 or np.hypot(*(static - c[:2]).T).min() >= 6]

    def measure(radius=80):
        nonlocal expect
        dots = []
        for _ in range(3):
            _, f = cam.frame(skip=2)
            seen = [c for c in moving(f) if np.linalg.norm(c - expect) < radius]
            if seen:
                dots.append(min(seen, key=lambda c: np.linalg.norm(c - expect)))
        if len(dots) < 2:
            return None
        dot = np.median(dots, axis=0)
        expect = dot
        track.append((time.monotonic() - t0, float(dot[0]), float(dot[1])))
        return dot

    results = {}
    quad, hits, corners, x = None, [], [], None
    status = 1
    try:
        cam.frame(skip=5, timeout=10)
        # static red spots: present at the same pixel for three different poses
        home = [float(v) for v in args.home.split(",")]
        views = []
        for dp in (-3.0, 3.0, 0.0):
            go(home[0] + dp, home[1], settle=0.6)
            _, f = cam.frame(skip=3)
            views.append(np.array([c[:2] for c in candidates(f)]).reshape(-1, 2))
        static = np.array([c for c in views[0]
                           if all(len(v) and np.hypot(*(v - c).T).min() < 4 for v in views[1:])]
                          ).reshape(-1, 2)
        xs = find_x(f)
        if xs is None:
            raise RuntimeError("看不到 X")
        quad, _, _ = find_paper(f, xs)
        cv2.imwrite(str(folder / "start.jpg"), f)
        poly = np.float32(quad).reshape(-1, 1, 2)
        log(event="paper", quad=quad.tolist(), static=len(static))

        # 1. plane scan
        log(event="scan_begin")
        for tilt in grid(args.tilt):
            for pan in grid(args.pan):
                go(pan, tilt, settle=0.25)
                _, f = cam.frame(skip=2)
                on = [c for c in moving(f) if cv2.pointPolygonTest(poly, (float(c[0]), float(c[1])), True) >= -8]
                groups = []
                for c in on:
                    if all(np.linalg.norm(c - g) > 10 for g in groups):
                        groups.append(c)
                if len(groups) == 1:
                    hits.append({"pan": pan, "tilt": tilt, "u": float(groups[0][0]), "v": float(groups[0][1])})
                    track.append((time.monotonic() - t0, float(groups[0][0]), float(groups[0][1])))
        log(event="scan_end", poses=len(grid(args.pan)) * len(grid(args.tilt)), hits=len(hits))
        if len(hits) < 6:
            raise RuntimeError("平面掃描命中點太少")
        pix = np.array([[h["u"], h["v"]] for h in hits])
        ang = np.array([[h["pan"], h["tilt"]] for h in hits])
        for k, c in enumerate(quad):
            j = int(np.argmin(np.hypot(*(pix - c).T)))
            corners.append({"corner": c.tolist(), "pan": ang[j, 0], "tilt": ang[j, 1],
                            "dot": pix[j].tolist(), "gap_px": float(np.hypot(*(pix[j] - c)))})
        log(event="plane", corners=[{k: (round(v, 1) if isinstance(v, float) else v) for k, v in c.items()}
                                    for c in corners])

        # 2. aim: jump from a local affine fit, then compass search
        _, f = cam.frame(skip=2)
        xs = find_x(f)
        if xs is None:
            raise RuntimeError("看不到 X")
        x = np.array(xs[0])
        near = np.argsort(np.hypot(*(pix - x).T))[:6]
        A = np.column_stack([pix[near], np.ones(len(near))])
        coef, *_ = np.linalg.lstsq(A, ang[near], rcond=None)
        jump = np.array([*x, 1.0]) @ coef
        lo, hi = ang.min(axis=0), ang.max(axis=0)
        jump = np.clip(jump, lo, hi)
        log(event="aim_begin", x=x.round(1).tolist(), jump=jump.round(2).tolist())
        t_aim = time.monotonic()
        go(*jump)
        expect = pix[near[0]]
        dot = measure(radius=200)
        if dot is None:
            raise RuntimeError("跳到初始角度後看不到紅點")
        best = [list(pose), float(np.linalg.norm(x - dot)), dot]
        log(event="jump_result", dot=dot.round(1).tolist(), err=round(best[1], 1))
        moves = [(1, 0), (-1, 0), (0, 1), (0, -1)]
        size, last_good, trials = 2.0, 0, 0
        while best[1] > args.tolerance and size >= 0.5 and trials < args.trials:
            improved = False
            for m in [last_good] + [j for j in range(4) if j != last_good]:
                trials += 1
                go(best[0][0] + moves[m][0] * size, best[0][1] + moves[m][1] * size)
                d = measure()
                err = float("inf") if d is None else float(np.linalg.norm(x - d))
                log(event="trial", n=trials, size=size, pan=pose[0], tilt=pose[1], err=round(err, 1))
                if err < best[1] - 1:
                    best, last_good, improved = [list(pose), err, d], m, True
                    break
                expect = best[2]
                go(*best[0])
                d = measure()
                if d is not None:
                    best[1], best[2] = float(np.linalg.norm(x - d)), d
                if trials >= args.trials:
                    break
            if not improved:
                size /= 2
        go(*best[0])
        results = {"x": x.tolist(), "jump": jump.tolist(), "dot": best[2].tolist(),
                   "err_px": best[1], "pan": best[0][0], "tilt": best[0][1], "trials": trials,
                   "aim_seconds": round(time.monotonic() - t_aim, 1)}
        log(event="aim_end", **{k: (round(v, 2) if isinstance(v, float) else v) for k, v in results.items()})
        status = 0 if best[1] <= args.tolerance else 1
        time.sleep(args.dwell)
    except RuntimeError as exc:
        log(event="stop", reason=str(exc), pan=pose[0], tilt=pose[1])
        status = 2
    finally:
        cam.close()
        worker.stdin.close()
        worker.wait(timeout=10)
        log(event="released", pan=pose[0], tilt=pose[1])
    (folder / "results.json").write_text(json.dumps(
        {"paper": None if quad is None else quad.tolist(), "hits": hits, "corners": corners,
         "aim": results, "track": track}, ensure_ascii=False, indent=1, default=float))
    if quad is not None:
        render(folder, quad, hits, corners, x, results, events, track, cam.stamps, t0)
    return status


def render(folder, quad, hits, corners, x, aim, events, track, stamps, t0):
    def draw(img):
        cv2.polylines(img, [np.int32(quad)], True, (255, 255, 0), 2)
        for h in hits:
            cv2.circle(img, (int(h["u"]), int(h["v"])), 3, (0, 140, 255), -1)
        for k, c in enumerate(corners):
            p = np.int32(c["dot"])
            cv2.circle(img, p, 8, (255, 0, 255), 2)
            cv2.putText(img, f"C{k + 1} ({c['pan']:.0f},{c['tilt']:.0f})", p + (10, -8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 255), 2)
        if x is not None:
            cv2.drawMarker(img, np.int32(x), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
        return img

    img = draw(cv2.imread(str(folder / "start.jpg")))
    if aim:
        cv2.circle(img, np.int32(aim["dot"]), 6, (0, 0, 255), -1)
    cv2.imwrite(str(folder / "plane.jpg"), img)

    frames = list(read_frames((folder / "video.mjpeg").read_bytes()))
    if not frames:
        return
    marks = {e["event"]: e["t"] for e in events}
    h, w = frames[0].shape[:2]
    out = cv2.VideoWriter(str(folder / "plane.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15, (w // 2, h // 2))
    for f, s in zip(frames, stamps):
        if f is None:
            continue
        t = s - t0
        phase = ("1 plane scan" if marks.get("scan_begin", 1e9) <= t < marks.get("aim_begin", 1e9)
                 else "2 aim at X" if t >= marks.get("aim_begin", 1e9) else "setup")
        cv2.polylines(f, [np.int32(quad)], True, (255, 255, 0), 2)
        pts = [(u, v) for tt, u, v in track if tt <= t]
        for u, v in pts:
            cv2.circle(f, (int(u), int(v)), 3, (0, 140, 255), -1)
        if x is not None and t >= marks.get("aim_begin", 1e9):
            cv2.drawMarker(f, np.int32(x), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
        cv2.putText(f, f"{phase}   t = {t:5.1f} s", (20, h - 25), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (255, 255, 255), 2)
        out.write(cv2.resize(f, (w // 2, h // 2)))
    out.release()


if __name__ == "__main__":
    raise SystemExit(main())
