#!/usr/bin/env python3
"""Compare the boxes from detect_drive with KITTI's labels. The rule is in docs/matching_rule.md.

python3 tools/evaluate.py DRIVE_FOLDER:BOXES.csv [DRIVE_FOLDER:BOXES.csv ...]

Prints the share of labels found by class and distance, for all given drives together.
Only uses Python's standard library.
"""
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path

from read_labels import read_labels

CLASSES = {"Car": "Car", "Van": "Car", "Pedestrian": "Pedestrian", "Person (sitting)": "Pedestrian",
           "Cyclist": "Cyclist"}
LIMIT = {"Car": 2.0, "Pedestrian": 1.0, "Cyclist": 1.0}  # metres between the two centres
RANGES = ["0-20 m", "20-40 m", "40+ m"]
MIN_OVERLAP = 0.3  # for the stricter measure
HALF_VIEW = math.radians(40)  # the camera sees about 40 degrees to each side


def range_of(label):
    distance = math.hypot(label["x"], label["y"])
    return RANGES[0] if distance < 20 else RANGES[1] if distance < 40 else RANGES[2]


def match(labels, boxes):
    """Pairs of (label number, box number) for one frame. Closest first, each used once."""
    pairs = []
    for i, label in enumerate(labels):
        for j, box in enumerate(boxes):
            distance = math.hypot(label["x"] - box["x"], label["y"] - box["y"])
            if distance < LIMIT[CLASSES[label["class"]]]:
                pairs.append((distance, i, j))
    used_labels, used_boxes, matches = set(), set(), []
    for _, i, j in sorted(pairs):
        if i not in used_labels and j not in used_boxes:
            used_labels.add(i)
            used_boxes.add(j)
            matches.append((i, j))
    return matches


def corners(box):
    """The four corners on the ground, counter-clockwise."""
    c, s = math.cos(box["yaw"]), math.sin(box["yaw"])
    a, b = box["length"] / 2, box["width"] / 2
    return [(box["x"] + c * u - s * v, box["y"] + s * u + c * v) for u, v in [(a, b), (-a, b), (-a, -b), (a, -b)]]


def area(polygon):
    return sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1])) / 2


def overlap(first, second):
    """Shared area divided by the area of both together, seen from above. 0 = apart, 1 = identical."""
    shape, cutter = corners(first), corners(second)
    # Cut the first box along each side of the second one and keep the inner part.
    for (x1, y1), (x2, y2) in zip(cutter, cutter[1:] + cutter[:1]):
        def inside(p):
            return (x2 - x1) * (p[1] - y1) - (y2 - y1) * (p[0] - x1)  # above 0 = left of the side
        rest = []
        for p, q in zip(shape, shape[1:] + shape[:1]):
            if inside(p) >= 0:
                rest.append(p)
            if (inside(p) >= 0) != (inside(q) >= 0):  # this edge crosses the cut
                t = inside(p) / (inside(p) - inside(q))
                rest.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
        shape = rest
        if not shape:
            return 0.0
    shared = area(shape)
    return shared / (area(corners(first)) + area(corners(second)) - shared)


def by_frame(rows):
    frames = defaultdict(list)
    for row in rows:
        frames[row["frame"]].append(row)
    return frames


def evaluate(scans, labels, boxes):
    """`scans` are the frame numbers with a scan. Returns counts by (class, range): all labels, found,
    and found with a box that also fits. The last value is the number of extra boxes."""
    labels = by_frame(r for r in labels if r["class"] in CLASSES and r["truncation"] not in (2, 3))
    boxes = by_frame(boxes)
    total, found, fits, extra = defaultdict(int), defaultdict(int), defaultdict(int), 0
    for frame in scans:
        matches = match(labels[frame], boxes[frame])
        for label in labels[frame]:
            total[CLASSES[label["class"]], range_of(label)] += 1
        for i, j in matches:
            label = labels[frame][i]
            key = CLASSES[label["class"]], range_of(label)
            found[key] += 1
            fits[key] += overlap(label, boxes[frame][j]) >= MIN_OVERLAP
        used = {j for _, j in matches}
        extra += sum(abs(math.atan2(box["y"], box["x"])) < HALF_VIEW
                     for j, box in enumerate(boxes[frame]) if j not in used)
    return total, found, fits, extra


def read_boxes(path):
    with open(path, encoding="utf-8") as f:
        return [{"frame": int(r["frame"]), **{k: float(r[k]) for k in ("x", "y", "length", "width", "yaw")}}
                for r in csv.DictReader(f)]


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    total, found, fits, extra, scan_count = defaultdict(int), defaultdict(int), defaultdict(int), 0, 0
    for argument in sys.argv[1:]:
        drive, boxes = argument.rsplit(":", 1)
        scans = sorted(int(p.stem) for p in Path(drive, "velodyne_points", "data").glob("*.bin"))
        if not scans:
            sys.exit(f"No scans in {drive}")
        *counts, e = evaluate(scans, read_labels(Path(drive, "tracklet_labels.xml")), read_boxes(boxes))
        for total_count, drive_count in zip((total, found, fits), counts):
            for key, n in drive_count.items():
                total_count[key] += n
        extra += e
        scan_count += len(scans)

    def cell(counts, classes, ranges):
        n = sum(total[c, r] for c in classes for r in ranges)
        k = sum(counts[c, r] for c in classes for r in ranges)
        return f"{100 * k / n:.0f}% ({k}/{n})" if n else "no labels"

    for title, counts in [("Found (centre close enough)", found),
                          (f"Found, and the box fits (overlap {MIN_OVERLAP} or more)", fits)]:
        print(f"{title}\n\n| Class | " + " | ".join(RANGES) + " | All |")
        print("|---" * (len(RANGES) + 2) + "|")
        for name, classes in [*((c, [c]) for c in LIMIT), ("All", list(LIMIT))]:
            cells = [cell(counts, classes, [r]) for r in RANGES] + [cell(counts, classes, RANGES)]
            print(f"| {name} | " + " | ".join(cells) + " |")
        print()
    print(f"{scan_count} scans, {extra / scan_count:.1f} extra boxes per scan in the camera's view")


if __name__ == "__main__":
    main()
