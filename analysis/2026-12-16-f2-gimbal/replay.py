"""Build the offline viewer, optionally checking the saved image measurements."""

import argparse
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
PHOTOS = HERE.parents[1] / "recordings" / HERE.name / "range"


def projected_angle(image):
    """Estimate the panel direction from parallel edges in the P125 side view."""
    import math
    from statistics import median
    import cv2

    lines = cv2.createLineSegmentDetector().detect(image)[0]
    if lines is None:
        raise ValueError("No panel edges")
    angles = []
    for x, y, x2, y2 in lines.reshape(-1, 4):
        angle = math.degrees(math.atan2(float(y2 - y), float(x2 - x))) % 180
        if (
            min(x, x2) > 335
            and (x + x2) / 2 < 499
            and (y + y2) / 2 < 150
            and math.hypot(x2 - x, y2 - y) > 41
            and 50 < angle < 135
        ):
            angles.append(round(angle, 1))
    if not angles:
        raise ValueError("No matching panel edges")
    return round(180 - median(angles), 1)


def check_images(rows):
    import cv2

    checked = 0
    for row in rows:
        for prefix, key in (("", "side_deg"), ("peak_", "peak_side_deg")):
            path = PHOTOS / (prefix + row["photo"])
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise FileNotFoundError(path)
            if row[key] == "":
                continue
            angle = projected_angle(image if prefix else image[:360, 385:935])
            if abs(angle - row[key]) > 0.11:
                raise ValueError(f"{path.name}: measured {angle}, recorded {row[key]}")
            checked += 1
    print(f"Checked {len(rows)*2} images and {checked} projected angles")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-images", action="store_true")
    args = parser.parse_args()
    with (HERE / "sweep.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    # The viewer's segment bookmarks and reference curve use this run's order.
    if len(rows) != 108 or [int(r["tilt_cmd"]) for r in rows[10:18]] != list(range(20, 91, 10)):
        raise ValueError("Expected the original 108-step sweep in capture order")
    for row in rows:
        for key in ("side_deg", "peak_side_deg"):
            if row[key]:
                row[key] = float(row[key])
    if args.check_images:
        check_images(rows)
    template = (HERE / "viewer.html").read_text()
    output = HERE / "replay.html"
    output.write_text(template.replace("SWEEP_DATA", json.dumps(rows).replace("<", r"\u003c")))
    print(output)


if __name__ == "__main__":
    main()
