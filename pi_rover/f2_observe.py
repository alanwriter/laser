"""One OV5647 still per request. Only the Python standard library and rpicam-still."""

import json
import struct
import subprocess
import sys


def candidate(bmp):
    """Estimate area of the largest compact green patch on a 2-pixel grid."""
    if len(bmp) < 54 or bmp[:2] != b"BM":
        raise ValueError("Expected BMP")
    offset, width, height, planes, bits, compression = struct.unpack_from("<I4xiiHHI", bmp, 10)
    if (width, abs(height), planes, bits, compression) != (640, 480, 1, 24, 0):
        raise ValueError("Expected 640x480 uncompressed BGR24")
    if offset < 54 or len(bmp) < offset + 640 * 480 * 3:
        raise ValueError("Truncated BMP")
    points = set()
    for y in range(0, 480, 2):
        row = offset + y * 640 * 3
        for x in range(0, 640, 2):
            i = row + x * 3
            b, g, r = bmp[i:i+3]
            if g >= 105 and g - r >= 8 and g - b >= 22:
                points.add((x, y))
    largest = 0
    while points:
        x, y = points.pop()
        queue = [(x, y)]
        left = right = x
        top = bottom = y
        for x, y in queue:
            left, right = min(x, left), max(x, right)
            top, bottom = min(y, top), max(y, bottom)
            for other in ((x-2, y), (x+2, y), (x, y-2), (x, y+2)):
                if other in points:
                    points.remove(other)
                    queue.append(other)
        area = len(queue) * 4
        if area >= 1200 and area >= 0.18 * (right-left+2) * (bottom-top+2):
            largest = max(largest, area)
    return largest / (640 * 480)


if __name__ == "__main__":
    mode = sys.argv[1]
    if mode not in ("report", "confirm"):
        raise SystemExit("Expected report or confirm")
    data = subprocess.check_output([
        "rpicam-still", "-n", "-t", "1200", "--width", "640", "--height", "480",
        "--rotation", "180", "--verbose", "0", "-e", "bmp" if mode == "report" else "jpg", "-o", "-",
    ], timeout=10)
    if mode == "report":
        print(json.dumps({"area_fraction": candidate(data)}))
    else:
        sys.stdout.buffer.write(data)
