"""Mac capture for the fixed F2 side view. Offline replay lives in replay.py."""

import argparse
from pathlib import Path
import shlex
import subprocess
import sys
import time

import cv2
import numpy as np


def save(path, image):
    if not cv2.imwrite(path, image):
        raise OSError(f"Cannot save {path}")


def capture(args, cap, ref, log):
    remote = Path(__file__).with_name("f2_worker.py").read_text()
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

    def frame(sec):
        stop = time.monotonic() + sec
        while True:
            ok, im = cap.read()
            if not (ok and im.shape == ref.shape and (im.std() > 15)):
                raise RuntimeError('Check failed: ok and im.shape == ref.shape and (im.std() > 15)')
            if time.monotonic() > stop:
                break
        if cv2.absdiff(im, ref)[368:545, 415:660].mean() >= 23:
            raise RuntimeError('base shifted')
        b, g, r = cv2.split(im[:340, 490:930])
        if np.count_nonzero((r > 218) & (g < 100) & (b < 140)) >= 140:
            raise RuntimeError('unexpected red light')
        return im

    def crop(im):
        return im[:360, 385:935]
    last = {'t': args.tilt, 'p': args.pan}
    print('photo,pin,command_deg,us,highs,pan_cmd,tilt_cmd,frames,peak,after', file=log)
    frame(1.4)
    command = [
        "ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
        "-o", "StrictHostKeyChecking=yes", "pi-follower2",
        "python3 -u -c " + shlex.quote(remote),
    ]
    with subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
    ) as proc:
        try:
            if proc.stdout.readline().strip() != 'READY':
                raise RuntimeError("F2 did not report ready")
            print('Ready. p/t degrees, q exits', flush=True)
            for line in sys.stdin:
                if line.strip() == 'q':
                    break
                axis, *angles = line.split()
                if axis not in last:
                    raise RuntimeError('Check failed: axis in last')
                for a in map(int, angles):
                    step = abs(a - last[axis])
                    if not (step <= 10 and 20 <= a <= 160):
                        raise RuntimeError('Check failed: step <= 10 and 20 <= a <= 160')
                    prev = frame(0.26)
                    print(13 if axis == 't' else 12, a, file=proc.stdin, flush=True)
                    frames = []
                    until = time.monotonic() + 0.96
                    while time.monotonic() < until:
                        ok, f = cap.read()
                        if not ok:
                            raise RuntimeError('Check failed: ok')
                        frames.append(crop(f))
                    ack = proc.stdout.readline().strip()
                    if not ack.startswith('released'):
                        raise RuntimeError(ack)
                    last[axis] = a
                    im = frame(0.1)
                    diff = cv2.absdiff(crop(im), crop(prev))
                    motion = np.count_nonzero(diff.max(axis=2) > 45)
                    name = f"{time.time_ns()}_P{last['p']}_T{last['t']}"
                    save(name + '.jpg', im)
                    peaks = [np.count_nonzero(cv2.absdiff(f, crop(prev)).max(axis=2) > 45) for f in frames]
                    save('peak_' + name + '.jpg', frames[np.argmax(peaks)])
                    save('pre_' + name + '.jpg', crop(prev))
                    print(name + '.jpg', *ack.split()[1:], last['p'], last['t'], len(frames), max(peaks), motion, sep=',', file=log)
                    save('last.jpg', crop(im))
                    print(ack, 'peak', max(peaks), 'after', motion, flush=True)
                    if (
                        (axis == "p" and step >= 5 and motion < 1700)
                        or int(ack.split()[-1]) < 5
                        or (axis == "t" and max(peaks) > 30000)
                    ):
                        print('Review', flush=True)
                        break
                print('waiting', flush=True)
        finally:
            proc.stdin.close()
            proc.wait(5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=int, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--pan", type=int, required=True)
    parser.add_argument("--tilt", type=int, required=True)
    parser.add_argument("--laser-and-wheels-disconnected", action="store_true", required=True)
    args = parser.parse_args()
    if not (20 <= args.pan <= 160 and 20 <= args.tilt <= 160):
        parser.error("Expected last commands within 20–160 degrees")
    ref = cv2.imread(str(args.reference))
    if ref is None or ref.shape != (720, 1280, 3):
        parser.error("Expected a 1280 x 720 reference with the original camera framing")
    with open("capture.csv", "x", buffering=1) as log:
        cap = cv2.VideoCapture(args.camera, cv2.CAP_AVFOUNDATION)
        try:
            capture(args, cap, ref, log)
        finally:
            cap.release()


if __name__ == "__main__":
    main()
