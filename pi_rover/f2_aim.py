"""F2 visual aiming: move the pan/tilt so the green X lands on the laser dot.

Superseded 2026-12-17: the camera turned out NOT to move with the gimbal; see
aim_f2_refine.py and analysis/2026-12-17-f2-laser-aim/README.md.

Camera and laser both ride on the gimbal, so the laser dot stays at an almost
fixed pixel while the X slides across the image.  The dot pixel is detected
once at the start (it must be the only small bright blob outside the X); the
loop then turns the gimbal until the X centroid reaches that pixel.

Runs on F2 with the standard library, lgpio and rpicam-vid only:
    ssh pi-follower2 python3 - --pan 90 --tilt 90 < pi_rover/f2_aim.py
Limits follow the 2026-12-16 bench test: pan 20-160, tilt 20-90 (above 90 the
old bracket stalls), each servo burst bounded and released.
"""

import argparse
import json
import os
import socket
import subprocess
import sys
import threading
import time

W, H = 640, 480
FRAME = W * H * 3 // 2
PAN_PIN, TILT_PIN = 12, 13
PAN_RANGE, TILT_RANGE = (20.0, 160.0), (20.0, 90.0)
MAX_STEP = 5.0


def green_x(frame):
    """Centroid, bbox and sample count of the largest green blob (2x2 grid)."""
    y_plane, u0, v0 = 0, W * H, W * H + W * H // 4
    points = set()
    for cy in range(H // 2):
        urow, yrow = u0 + cy * (W // 2), y_plane + 2 * cy * W
        for cx in range(W // 2):
            u = frame[urow + cx] - 128
            v = frame[v0 - u0 + urow + cx] - 128
            if u >= 0 or v >= 0:
                continue
            y = frame[yrow + 2 * cx]
            r = y + 1.402 * v
            g = y - 0.344 * u - 0.714 * v
            b = y + 1.772 * u
            if g >= 60 and g - r >= 8 and g - b >= 15:
                points.add((cx, cy))
    best = None
    while points:
        seed = points.pop()
        queue = [seed]
        for x, y in queue:
            for other in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                if other in points:
                    points.remove(other)
                    queue.append(other)
        if best is None or len(queue) > len(best):
            best = queue
    if best is None or len(best) < 150:
        return None
    xs = [2 * x + 0.5 for x, _ in best]
    ys = [2 * y + 0.5 for _, y in best]
    return {"x": sum(xs) / len(xs), "y": sum(ys) / len(ys), "n": len(best),
            "box": [min(xs) - 1, min(ys) - 1, max(xs) + 1, max(ys) + 1]}


def bright_blobs(frame, threshold=240):
    """Small saturated blobs in the Y plane (the laser dot core is near white)."""
    points = set()
    for y in range(H):
        row = frame[y * W:(y + 1) * W]
        if max(row) < threshold:
            continue
        for x, value in enumerate(row):
            if value >= threshold:
                points.add((x, y))
    blobs = []
    while points:
        seed = points.pop()
        queue = [seed]
        for x, y in queue:
            for other in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                if other in points:
                    points.remove(other)
                    queue.append(other)
        if 2 <= len(queue) <= 80:
            blobs.append((sum(p[0] for p in queue) / len(queue),
                          sum(p[1] for p in queue) / len(queue), len(queue)))
    return blobs


def find_dot(frame, x):
    """The single small bright blob outside the X box, with margin."""
    left, top, right, bottom = x["box"]
    outside = [b for b in bright_blobs(frame)
               if not (left - 6 <= b[0] <= right + 6 and top - 6 <= b[1] <= bottom + 6)]
    return outside


class Camera:
    def __init__(self):
        self.proc = subprocess.Popen(
            ["rpicam-vid", "-n", "-t", "0", "--codec", "yuv420", "--width", str(W),
             "--height", str(H), "--rotation", "180", "--framerate", "10", "--ev", "-3", "--verbose", "0",
             "-o", "-"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.latest = None
        self.count = 0
        self.lock = threading.Lock()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while True:
            data = self.proc.stdout.read(FRAME)
            if len(data) < FRAME:
                return
            with self.lock:
                self.latest, self.count = data, self.count + 1

    def fresh(self, frames=4, timeout=5.0):
        """Wait for a few new frames so the image is taken after the move."""
        with self.lock:
            start = self.count
        stop = time.monotonic() + timeout
        while time.monotonic() < stop:
            with self.lock:
                if self.count >= start + frames:
                    return self.latest
            time.sleep(0.02)
        raise RuntimeError("Camera stream stalled")

    def close(self):
        self.proc.terminate()
        self.proc.wait(timeout=5)


def ready():
    if subprocess.check_output(["vcgencmd", "get_throttled"]).strip() != b"throttled=0x0":
        raise RuntimeError("Unexpected throttle flags")
    if not os.path.exists("/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"):
        raise RuntimeError("F2 USB serial device missing")
    pattern = "[s]ervo_hold.py|[f]ollower2?_formation.py|[l]eader_straight_calibration.py"
    if subprocess.run(["pgrep", "-f", pattern], stdout=subprocess.DEVNULL).returncode != 1:
        raise RuntimeError("Could not rule out a conflicting control process")


def burst(g, h, pin, angle, cycles=12):
    """Bounded servo pulses, then drive the pin low and release it."""
    us = int(544 + 1856 * angle / 180)
    g.gpio_claim_output(h, pin, 0)
    try:
        g.tx_servo(h, pin, us, 50, 0, cycles)
        stop = time.monotonic() + cycles * 0.02 + 0.3
        while g.tx_busy(h, pin, g.TX_PWM) and time.monotonic() < stop:
            time.sleep(0.01)
        if g.tx_busy(h, pin, g.TX_PWM):
            raise RuntimeError("PWM still busy after bounded burst")
    finally:
        g.gpio_write(h, pin, 0)
        g.gpio_free(h, pin)
    return us


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pan", type=float, required=True, help="last commanded pan")
    parser.add_argument("--tilt", type=float, required=True, help="last commanded tilt")
    parser.add_argument("--probe", type=float, default=4.0)
    parser.add_argument("--tolerance", type=float, default=8.0, help="pixels")
    parser.add_argument("--iterations", type=int, default=12)
    parser.add_argument("--save", default="/tmp/f2_aim")
    args = parser.parse_args()
    if socket.gethostname() != "pi-follower2":
        raise RuntimeError("Unexpected host")
    import lgpio as g

    def log(**event):
        event["t"] = round(time.monotonic() - t0, 2)
        print(json.dumps(event), flush=True)

    os.makedirs(args.save, exist_ok=True)
    t0 = time.monotonic()
    pose = [args.pan, args.tilt]
    ready()
    cam = Camera()
    h = g.gpiochip_open(0)
    step = 0

    def look(tag):
        nonlocal step
        frame = cam.fresh()
        with open(f"{args.save}/{step:02d}_{tag}.yuv", "wb") as f:
            f.write(frame)
        step += 1
        return frame, green_x(frame)

    def move(pan, tilt):
        pan = min(max(pan, PAN_RANGE[0]), PAN_RANGE[1])
        tilt = min(max(tilt, TILT_RANGE[0]), TILT_RANGE[1])
        for index, (pin, target) in enumerate(((PAN_PIN, pan), (TILT_PIN, tilt))):
            while abs(target - pose[index]) > 0.05:
                nxt = pose[index] + max(-MAX_STEP, min(MAX_STEP, target - pose[index]))
                ready()
                burst(g, h, pin, nxt)
                pose[index] = nxt
                ready()
        time.sleep(0.3)
        log(event="pose", pan=round(pose[0], 2), tilt=round(pose[1], 2))

    try:
        move(*pose)  # re-assert the last commanded pose
        frame, x = look("start")
        if x is None:
            log(event="stop", reason="X not visible at start")
            return 2
        dots = find_dot(frame, x)
        log(event="start", x=round(x["x"], 1), y=round(x["y"], 1), n=x["n"], dots=dots)
        if len(dots) != 1:
            log(event="stop", reason="need exactly one bright dot outside the X")
            return 2
        target = dots[0][:2]

        base = (x["x"], x["y"])
        move(pose[0] + args.probe, pose[1])
        _, xp = look("probe_pan")
        move(pose[0], pose[1] - args.probe)
        _, xt = look("probe_tilt")
        if xp is None or xt is None:
            log(event="stop", reason="X lost during probe")
            return 2
        a = ((xp["x"] - base[0]) / args.probe, (xp["y"] - base[1]) / args.probe)
        b = ((xt["x"] - xp["x"]) / -args.probe, (xt["y"] - xp["y"]) / -args.probe)
        det = a[0] * b[1] - b[0] * a[1]
        log(event="jacobian", pan_px_per_deg=[round(v, 2) for v in a],
            tilt_px_per_deg=[round(v, 2) for v in b], det=round(det, 2))
        if abs(det) < 4:
            log(event="stop", reason="probe moves too small or parallel")
            return 2

        x = xt
        best = None
        for i in range(args.iterations):
            ex, ey = target[0] - x["x"], target[1] - x["y"]
            err = (ex * ex + ey * ey) ** 0.5
            if best is None or err < best[0]:
                best = (err, list(pose))
            log(event="error", i=i, ex=round(ex, 1), ey=round(ey, 1), px=round(err, 1))
            if err <= args.tolerance:
                log(event="done", pan=pose[0], tilt=pose[1], px=round(err, 1))
                return 0
            dpan = 0.8 * (ex * b[1] - b[0] * ey) / det
            dtilt = 0.8 * (a[0] * ey - ex * a[1]) / det
            move(pose[0] + dpan, pose[1] + dtilt)
            _, x = look(f"iter{i}")
            if x is None:
                log(event="stop", reason="X lost")
                return 2
        log(event="unfinished", best_px=round(best[0], 1), best_pose=best[1], pose=pose)
        return 1
    finally:
        cam.close()
        g.gpiochip_close(h)
        log(event="released", pan=pose[0], tilt=pose[1])


if __name__ == "__main__":
    sys.exit(main())
