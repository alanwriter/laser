"""F2 laser aiming by plane mapping, then Broyden refinement (fixed camera).

1. Grid scan with both servos held; record the dot pixel at each pose.
2. RANSAC homography pixel -> (pan, tilt) on the target plane (Adafruit-style
   four-corner mapping, fitted on all scan points).  Paper corners = hull of
   dots that show a white core (only happens on white paper); visit them.
3. Jump to the X center, then refine with a Broyden-updated inverse Jacobian.
"""

import argparse
import json
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from aim_f2_loop import WORKER, find_x

PAN_RANGE, TILT_RANGE = (20.0, 160.0), (20.0, 120.0)


class Stream:
    def __init__(self, record=None):
        self.record_path = record
        self.record = open(record, "wb") if record else None
        self.stamps, self.wall = [], []
        self.proc = subprocess.Popen(
            ["ssh", "-o", "BatchMode=yes", "pi-follower2",
             "exec rpicam-vid -n --rotation 180 --width 1296 --height 972 --framerate 15 "
             "--codec mjpeg --quality 90 --ev -3 --verbose 0 -t 0 -o -"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.jpeg, self.count, self.lock = None, 0, threading.Lock()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buf = b""
        while True:
            chunk = self.proc.stdout.read1(65536)
            if not chunk:
                return
            buf += chunk
            while True:
                s = buf.find(b"\xff\xd8")
                e = buf.find(b"\xff\xd9", s + 2)
                if s < 0 or e < 0:
                    break
                with self.lock:
                    self.jpeg, self.count = buf[s:e + 2], self.count + 1
                    if self.record:
                        self.record.write(self.jpeg)
                        self.stamps.append(time.monotonic())
                        self.wall.append(time.time())
                buf = buf[e + 2:]

    def frame(self, skip=3, timeout=5):
        with self.lock:
            start = self.count
        stop = time.monotonic() + timeout
        while time.monotonic() < stop:
            with self.lock:
                if self.count >= start + skip:
                    data = self.jpeg
                    break
            time.sleep(0.01)
        else:
            raise RuntimeError("影像串流中斷")
        return data, cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)

    def close(self):
        self.proc.terminate()
        if self.record:
            with self.lock:
                self.record.close()
                self.record = None
            # wall-clock time (Unix seconds, Mac clock) of every recorded frame
            with open(str(self.record_path) + ".times.json", "w") as f:
                json.dump(self.wall, f)


def candidates(frame):
    """All red-ish small blobs and white cores with a red halo: (x, y, kind)."""
    b, g, r = cv2.split(frame.astype(np.int16))
    redness = r - np.maximum(b, g)
    out = []
    for kind, mask, hi in (("core", (r > 220) & (b > 170) & (g > 170), 100),
                           ("red", (redness > 35) & (r > 110), 300)):
        n, _, st, c = cv2.connectedComponentsWithStats(np.uint8(mask))
        for i in range(1, n):
            u, v = np.rint(c[i]).astype(int)
            if not 2 <= st[i, 4] < hi or min(u, v, 1296 - u, 972 - v) < 9:
                continue
            if kind == "core" and np.count_nonzero(redness[v-5:v+6, u-5:u+6] > 14) < 5:
                continue
            out.append((float(c[i][0]), float(c[i][1]), kind))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pan", default="101,119,3", help="start,stop,step")
    p.add_argument("--tilt", default="80,98,3")
    p.add_argument("--tolerance", type=float, default=6.0)
    p.add_argument("--hold", type=float, default=60.0, help="seconds to keep holding after done")
    args = p.parse_args()
    pans = np.arange(*[float(v) for v in args.pan.split(",")[:2]], float(args.pan.split(",")[2]))
    pans = np.append(pans, float(args.pan.split(",")[1]))
    tilts = np.arange(*[float(v) for v in args.tilt.split(",")[:2]], float(args.tilt.split(",")[2]))
    tilts = np.append(tilts, float(args.tilt.split(",")[1]))
    folder = Path("recordings/2026-12-17-f2-aim") / datetime.now().strftime("map.%H%M%S")
    folder.mkdir(parents=True)
    t0 = time.monotonic()

    def log(**event):
        event["t"] = round(time.monotonic() - t0, 2)
        line = json.dumps(event, ensure_ascii=False)
        print(line, flush=True)
        with (folder / "log.jsonl").open("a") as f:
            print(line, file=f)

    subprocess.run(["ssh", "pi-follower2", "cat > /tmp/f2_hold_worker.py"],
                   input=WORKER.read_bytes(), check=True, timeout=15)
    worker = subprocess.Popen(["ssh", "pi-follower2", "python3 -u /tmp/f2_hold_worker.py"],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    if not worker.stdout.readline().startswith("READY"):
        raise RuntimeError("worker not ready")
    cam = Stream()
    pose = [None, None]

    def go(pan, tilt, settle=0.3):
        pan = float(np.clip(pan, *PAN_RANGE))
        tilt = float(np.clip(tilt, *TILT_RANGE))
        for i, (pin, a) in enumerate(((12, pan), (13, tilt))):
            if pose[i] != a:
                worker.stdin.write(f"{pin} {a:.2f}\n")
                worker.stdin.flush()
                reply = worker.stdout.readline()
                if not reply.startswith("held"):
                    raise RuntimeError(f"worker: {reply!r}")
                pose[i] = a
        time.sleep(settle)

    try:
        cam.frame(skip=5, timeout=10)
        # 1. grid scan; tilt rows increasing, each row approached from low pan
        rows = []
        for tilt in tilts:
            go(pans[0] - 3, tilt, settle=0.25)
            for pan in pans:
                go(pan, tilt, settle=0.25)
                _, frame = cam.frame()
                rows.append({"pan": pan, "tilt": tilt, "c": candidates(frame)})
        x = None
        _, frame = cam.frame()
        xs = find_x(frame)
        if xs is None:
            raise RuntimeError("看不到 X")
        x = xs[0]
        cv2.imwrite(str(folder / "scene.jpg"), frame)
        # static blobs appear at the same place in many poses
        allc = np.array([(cx, cy) for r in rows for cx, cy, _ in r["c"]])
        static = []
        for cx, cy in allc:
            if np.count_nonzero(np.hypot(allc[:, 0] - cx, allc[:, 1] - cy) < 6) > 0.25 * len(rows):
                static.append((cx, cy))
        static = np.array(static) if static else np.zeros((0, 2))
        hits = []
        for r in rows:
            moving = [c for c in r["c"]
                      if len(static) == 0 or np.hypot(*(static - c[:2]).T).min() >= 6]
            # merge core/halo of one dot; keep a pose only if one dot remains
            groups = []
            for c in moving:
                for g in groups:
                    if np.hypot(c[0] - g[0][0], c[1] - g[0][1]) < 10:
                        g.append(c)
                        break
                else:
                    groups.append([c])
            if len(groups) == 1:
                g = groups[0]
                hits.append({"pan": r["pan"], "tilt": r["tilt"],
                             "u": float(np.mean([c[0] for c in g])),
                             "v": float(np.mean([c[1] for c in g])),
                             "paper": any(c[2] == "core" for c in g)})
        (folder / "scan.json").write_text(json.dumps({"rows": rows, "hits": hits}, default=float))
        log(event="scan", poses=len(rows), hits=len(hits), static=len(static),
            paper_hits=sum(h["paper"] for h in hits))
        if len(hits) < 6:
            raise RuntimeError("掃描命中點太少")
        # 2. homography pixel -> angles
        src = np.float32([[h["u"], h["v"]] for h in hits])
        dst = np.float32([[h["pan"], h["tilt"]] for h in hits])
        H, inl = cv2.findHomography(src, dst, cv2.RANSAC, 1.5)
        pred = cv2.perspectiveTransform(src[None], H)[0]
        res = np.hypot(*(pred - dst).T)
        log(event="homography", inliers=int(inl.sum()), median_deg=round(float(np.median(res)), 2),
            max_deg=round(float(res[inl.ravel() > 0].max()), 2))

        def angles(u, v):
            return cv2.perspectiveTransform(np.float32([[[u, v]]]), H)[0, 0]

        # overlay for the record
        vis = frame.copy()
        for h in hits:
            cv2.circle(vis, (int(h["u"]), int(h["v"])), 4, (0, 0, 255) if h["paper"] else (255, 0, 0), -1)
        paper = np.float32([[h["u"], h["v"]] for h in hits if h["paper"]])
        corners = []
        if len(paper) >= 4:
            hull = cv2.convexHull(paper)
            quad = cv2.approxPolyDP(hull, 0.05 * cv2.arcLength(hull, True), True).reshape(-1, 2)
            if len(quad) != 4:
                quad = cv2.boxPoints(cv2.minAreaRect(paper))
            corners = quad.tolist()
            cv2.polylines(vis, [np.int32(quad)], True, (0, 255, 255), 2)
        cv2.drawMarker(vis, (int(x[0]), int(x[1])), (0, 255, 0), cv2.MARKER_CROSS, 30, 2)
        cv2.imwrite(str(folder / "map.jpg"), vis)
        # visit the four corners of the paper region
        for k, (u, v) in enumerate(corners):
            a = angles(u, v)
            go(*a, settle=0.4)
            data, f = cam.frame()
            (folder / f"corner{k}.jpg").write_bytes(data)
            seen = [c for c in candidates(f)
                    if len(static) == 0 or np.hypot(*(static - c[:2]).T).min() >= 6]
            log(event="corner", k=k, pixel=[round(u), round(v)], pan=round(float(a[0]), 2),
                tilt=round(float(a[1]), 2), seen=[[round(c[0]), round(c[1])] for c in seen])
        # 3. jump to the X center, 4. Broyden refinement
        a = angles(*x)
        go(*a, settle=0.4)
        log(event="jump", x=[round(float(x[0]), 1), round(float(x[1]), 1)],
            pan=round(float(a[0]), 2), tilt=round(float(a[1]), 2))
        eps = 2.0
        J = np.column_stack([(angles(x[0] + eps, x[1]) - angles(x[0] - eps, x[1])) / (2 * eps),
                             (angles(x[0], x[1] + eps) - angles(x[0], x[1] - eps)) / (2 * eps)])
        expect, last = np.array(x, float), None
        for i in range(10):
            data, f = cam.frame()
            (folder / f"refine{i}.jpg").write_bytes(data)
            xs = find_x(f)
            if xs is not None:
                x = xs[0]
            seen = [np.array(c[:2]) for c in candidates(f)
                    if len(static) == 0 or np.hypot(*(static - c[:2]).T).min() >= 6]
            seen = [c for c in seen if np.linalg.norm(c - expect) < 80]
            if not seen:
                log(event="stop", reason="找不到紅點", i=i)
                return 2
            dot = min(seen, key=lambda c: np.linalg.norm(c - expect))
            if last is not None:
                dp, da = dot - last[0], np.array(pose) - last[1]
                if dp @ dp > 4:
                    J += np.outer(da - J @ dp, dp) / (dp @ dp)
            e = np.array(x) - dot
            log(event="refine", i=i, dot=dot.round(1).tolist(), x=np.round(x, 1).tolist(),
                err=round(float(np.linalg.norm(e)), 1), pan=pose[0], tilt=pose[1])
            if np.linalg.norm(e) <= args.tolerance:
                log(event="done", pan=pose[0], tilt=pose[1], err=round(float(np.linalg.norm(e)), 1))
                log(event="holding", seconds=args.hold)
                time.sleep(args.hold)
                return 0
            step = np.clip(0.8 * J @ e, -4, 4)
            last = (dot, np.array(pose))
            expect = dot + 0.8 * e
            go(pose[0] + step[0], pose[1] + step[1], settle=0.35)
        log(event="unfinished", pan=pose[0], tilt=pose[1])
        return 1
    except RuntimeError as exc:
        log(event="stop", reason=str(exc))
        return 2
    finally:
        cam.close()
        worker.stdin.close()
        worker.wait(timeout=10)
        log(event="released", pan=pose[0], tilt=pose[1])


if __name__ == "__main__":
    raise SystemExit(main())
