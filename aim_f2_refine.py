"""Bring the F2 laser dot onto the X center with local probes at every step.

The gimbal is near singular and the bracket has large backlash, so model-based
steps (homography, Broyden, local Jacobian) diverged.  This uses a compass
search: try one axis +/- step, keep it if the measured error drops, otherwise
return to the best pose; halve the step when no direction helps.
Static red spots are taken from an earlier aim_f2_map.py scan.
"""

import argparse
import json
import subprocess
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from aim_f2_loop import WORKER, find_x
from aim_f2_map import Stream, candidates


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--start", required=True, help="pan,tilt")
    p.add_argument("--expect", required=True, help="approximate dot pixel x,y at start")
    p.add_argument("--scan", required=True, help="scan.json from aim_f2_map.py")
    p.add_argument("--step", type=float, default=4.0)
    p.add_argument("--trials", type=int, default=40)
    p.add_argument("--tolerance", type=float, default=6.0)
    p.add_argument("--hold", type=float, default=60.0)
    args = p.parse_args()
    folder = Path("recordings/2026-12-17-f2-aim") / datetime.now().strftime("refine.%H%M%S")
    folder.mkdir(parents=True)
    t0 = time.monotonic()

    def log(**event):
        event["t"] = round(time.monotonic() - t0, 2)
        line = json.dumps(event, ensure_ascii=False)
        print(line, flush=True)
        with (folder / "log.jsonl").open("a") as f:
            print(line, file=f)

    rows = json.loads(Path(args.scan).read_text())["rows"]
    allc = np.array([(c[0], c[1]) for r in rows for c in r["c"]])
    static = np.array([c for c in allc
                       if np.count_nonzero(np.hypot(*(allc - c).T) < 6) > 0.25 * len(rows)])

    subprocess.run(["ssh", "pi-follower2", "cat > /tmp/f2_hold_worker.py"],
                   input=WORKER.read_bytes(), check=True, timeout=15)
    worker = subprocess.Popen(["ssh", "pi-follower2", "python3 -u /tmp/f2_hold_worker.py"],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    if not worker.stdout.readline().startswith("READY"):
        raise RuntimeError("worker not ready")
    cam = Stream()
    pose = [None, None]
    expect = np.array([float(v) for v in args.expect.split(",")])

    def go(pan, tilt, settle=0.5):
        for i, (pin, a) in enumerate(((12, pan), (13, tilt))):
            a = float(np.clip(a, 20, 160))
            if pose[i] != a:
                worker.stdin.write(f"{pin} {a:.2f}\n")
                worker.stdin.flush()
                if not worker.stdout.readline().startswith("held"):
                    raise RuntimeError("worker error")
                pose[i] = a
        time.sleep(settle)

    def measure(tag):
        nonlocal expect
        dots, xs = [], []
        for k in range(3):
            data, f = cam.frame(skip=2)
            if k == 0:
                (folder / f"{tag}.jpg").write_bytes(data)
            x = find_x(f)
            if x is not None:
                xs.append(x[0])
            seen = [np.array(c[:2]) for c in candidates(f)
                    if len(static) == 0 or np.hypot(*(static - c[:2]).T).min() >= 6]
            seen = [c for c in seen if np.linalg.norm(c - expect) < 100]
            if seen:
                dots.append(min(seen, key=lambda c: np.linalg.norm(c - expect)))
        if len(dots) < 2 or not xs:
            raise RuntimeError(f"{tag}: 看不清紅點或 X")
        dot, x = np.median(dots, axis=0), np.median(xs, axis=0)
        expect = dot
        return dot, x

    status = 1
    try:
        cam.frame(skip=5, timeout=10)
        go(*[float(v) for v in args.start.split(",")], settle=0.8)
        d0, x = measure("start")
        best = [list(pose), float(np.linalg.norm(x - d0)), d0]
        log(event="start", pan=pose[0], tilt=pose[1], dot=d0.round(1).tolist(),
            x=x.round(1).tolist(), err=round(best[1], 1))
        size, last_good, trials = args.step, 0, 0
        moves = [(1, 0), (-1, 0), (0, 1), (0, -1)]
        while size >= 0.5 and trials < args.trials:
            if best[1] <= args.tolerance:
                status = 0
                break
            improved = False
            for k in [last_good] + [m for m in range(4) if m != last_good]:
                trials += 1
                dp, dt = moves[k]
                go(best[0][0] + dp * size, best[0][1] + dt * size)
                try:
                    d, x = measure(f"t{trials:02d}")
                    err = float(np.linalg.norm(x - d))
                except RuntimeError:
                    err, d = float("inf"), None
                log(event="trial", n=trials, size=size, pan=round(pose[0], 2), tilt=round(pose[1], 2),
                    dot=None if d is None else d.round(1).tolist(), err=round(err, 1),
                    best=round(best[1], 1))
                if err < best[1] - 1:
                    best, last_good, improved = [list(pose), err, d], k, True
                    break
                # revert to the best pose and re-measure (backlash)
                expect = best[2]
                go(*best[0])
                try:
                    d, x = measure(f"t{trials:02d}_back")
                    best[1], best[2] = float(np.linalg.norm(x - d)), d
                except RuntimeError:
                    pass
            if not improved:
                size /= 2
        log(event="result", pan=round(pose[0], 2), tilt=round(pose[1], 2), err=round(best[1], 1),
            trials=trials)
        if status == 0:
            log(event="holding", seconds=args.hold)
            time.sleep(args.hold)
        else:
            log(event="unfinished", pan=pose[0], tilt=pose[1])
        return status
    except RuntimeError as exc:
        log(event="stop", reason=str(exc), pan=pose[0], tilt=pose[1])
        return 2
    finally:
        cam.close()
        worker.stdin.close()
        worker.wait(timeout=10)
        log(event="released", pan=pose[0], tilt=pose[1])


if __name__ == "__main__":
    raise SystemExit(main())
