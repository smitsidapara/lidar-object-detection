#!/usr/bin/env python3
"""Turn KITTI's hand-made labels ("tracklets") into a CSV like the one detect_drive writes.

python3 tools/read_labels.py DRIVE/tracklet_labels.xml outputs/labels_0005.csv

Only uses Python's standard library.
"""
import csv
import sys
import xml.etree.ElementTree as ET

COLUMNS = ["frame", "id", "class", "x", "y", "z", "length", "width", "height", "yaw", "occlusion", "truncation"]


def read_labels(xml_path):
    """One row per object and frame, in LiDAR coordinates. x, y, z is the centre of the box."""
    rows = []
    for track_id, track in enumerate(ET.parse(xml_path).getroot().findall("tracklets/item")):
        height = float(track.findtext("h"))
        first = int(track.findtext("first_frame"))
        for i, pose in enumerate(track.findall("poses/item")):
            rows.append({
                "frame": first + i, "id": track_id, "class": track.findtext("objectType"),
                "x": float(pose.findtext("tx")), "y": float(pose.findtext("ty")),
                "z": float(pose.findtext("tz")) + height / 2,  # KITTI stores the bottom of the box
                "length": float(track.findtext("l")), "width": float(track.findtext("w")), "height": height,
                "yaw": float(pose.findtext("rz")),
                "occlusion": int(pose.findtext("occlusion")),    # 0 visible, 1 partly, 2 fully hidden
                "truncation": int(pose.findtext("truncation")),  # 0 in the image, 1 cut off, 2 outside, 3 behind
            })
    return sorted(rows, key=lambda r: (r["frame"], r["id"]))


def main():
    if len(sys.argv) != 3:
        sys.exit("Usage: read_labels.py <tracklet_labels.xml> <output.csv>")
    rows = read_labels(sys.argv[1])
    with open(sys.argv[2], "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(rows)} labels, {len({r['id'] for r in rows})} objects, saved {sys.argv[2]}")


if __name__ == "__main__":
    main()
