#!/usr/bin/env python3
"""Make the demo video from the detector's real output: camera on top, LiDAR below, one step at a time.

ros2 run lidar_object_detection detect_drive $DRIVE outputs/final_0051.csv --save-groups outputs/groups_0051
python3 tools/make_demo.py $DRIVE outputs/final_0051.csv outputs/groups_0051 docs/demo.mp4

Needs numpy, OpenCV and ffmpeg, the drive's image_02 folder and KITTI's calibration files next to the drive.
"""
import csv
import math
import subprocess
import sys
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np

from evaluate import CLASSES, match
from read_labels import read_labels

WIDTH, HEIGHT = 1080, 1350  # 4:5, the tallest format LinkedIn shows in full
CAMERA_TOP, CAMERA_HEIGHT = 150, 326
VIEW_TOP = CAMERA_TOP + CAMERA_HEIGHT
VIEW_HEIGHT = 680
FPS = 10  # one LiDAR scan per picture, so the video runs in real time
BACKGROUND = (26, 22, 20)  # colours are blue, green, red
WHITE, GREY = (245, 245, 245), (170, 165, 160)
CLASS_COLOUR = {"Car": (255, 190, 60), "Pedestrian": (120, 110, 255), "Cyclist": (90, 230, 120)}
OTHER = (120, 115, 110)

# (seconds, what to draw, headline, explanation)
STEPS = [
    (5, "raw", "Raw LiDAR", "About 115,000 points per scan, 10 scans per second"),
    (5, "ground", "1. Find the road", "RANSAC fits a plane. Orange points are ground"),
    (5, "groups", "2. Group the rest", "Points closer than 0.7 m belong together"),
    (15, "boxes", "3. Fit a box to each group", "Turned to follow the sides of the object"),
]
END_SECONDS = 6


def text(image, words, x, y, size=1.0, colour=WHITE, thick=2):
    cv2.putText(image, words, (int(x), int(y)), cv2.FONT_HERSHEY_DUPLEX, size, colour, thick, cv2.LINE_AA)


def read_calibration(day):
    """The matrix that turns LiDAR coordinates into pixels of the left colour camera."""
    def read(name):
        rows = {}
        for line in (day / name).read_text().splitlines():
            key, _, values = line.partition(":")
            try:
                rows[key] = np.array([float(v) for v in values.split()])
            except ValueError:
                pass  # the calibration date
        return rows
    camera, lidar = read("calib_cam_to_cam.txt"), read("calib_velo_to_cam.txt")
    move, turn = np.eye(4), np.eye(4)
    move[:3, :3], move[:3, 3] = lidar["R"].reshape(3, 3), lidar["T"]
    turn[:3, :3] = camera["R_rect_00"].reshape(3, 3)
    return camera["P_rect_02"].reshape(3, 4) @ turn @ move


def view_matrix(eye, target, focal):
    """The matrix of a virtual camera that looks from `eye` to `target`."""
    eye, target = np.array(eye, float), np.array(target, float)
    forward = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    rotation = np.array([right, np.cross(forward, right), forward])
    pixels = np.array([[focal, 0, WIDTH / 2], [0, focal, VIEW_HEIGHT / 2], [0, 0, 1]])
    return pixels @ np.hstack([rotation, (-rotation @ eye)[:, None]])


VIEW = view_matrix((-13, 0, 10), (13, 0, -2), 850)


def project(matrix, points):
    p = np.c_[points, np.ones(len(points))] @ matrix.T
    return p[:, :2] / np.maximum(p[:, 2:], 1e-6), p[:, 2]


def draw_points(image, points, colours):
    pixels, depth = project(VIEW, points)
    x, y = pixels.astype(int).T
    keep = (depth > 1) & (x >= 0) & (x < WIDTH - 1) & (y >= 0) & (y < VIEW_HEIGHT - 1)
    order = np.flatnonzero(keep)[np.argsort(-depth[keep])]  # far points first, so near ones cover them
    for dx, dy in [(0, 0), (1, 0), (0, 1), (1, 1)]:
        image[y[order] + dy, x[order] + dx] = colours[order]


def draw_box(image, matrix, box, colour, thick):
    c, s = math.cos(box["yaw"]), math.sin(box["yaw"])
    corners = []
    for number in range(8):  # one bit per axis, as in detector_node.cpp
        a = (0.5 if number & 1 else -0.5) * box["length"]
        b = (0.5 if number & 2 else -0.5) * box["width"]
        corners.append((box["x"] + c * a - s * b, box["y"] + s * a + c * b,
                        box["z"] + (0.5 if number & 4 else -0.5) * box["height"]))
    pixels, depth = project(matrix, np.array(corners))
    if depth.min() < 1:
        return
    for start in range(8):
        for bit in (1, 2, 4):
            if not start & bit:
                p, q = pixels[start].round().astype(int), pixels[start | bit].round().astype(int)
                cv2.line(image, p.tolist(), q.tolist(), colour, thick, cv2.LINE_AA)


def point_colours(kind, points, groups):
    height = np.clip((points[:, 2] + 2) / 4 * 255, 0, 255).astype(np.uint8)
    colours = cv2.applyColorMap(height[:, None], cv2.COLORMAP_VIRIDIS)[:, 0]
    ground = groups < 0
    if kind == "ground":
        colours[~ground] = (150, 145, 140)
        colours[ground] = (40, 140, 255)
    elif kind in ("groups", "boxes"):
        palette = np.random.default_rng(3).integers(90, 256, (1000, 3)).astype(np.uint8)
        colours = palette[groups % 1000] if kind == "groups" else np.full_like(colours, 200)
        colours[ground] = (70, 62, 56)
    return colours


def draw_frame(job):
    kind, headline, explanation, scan, image_file, groups_file, labels, boxes, matrix = job
    frame = np.full((HEIGHT, WIDTH, 3), BACKGROUND, np.uint8)
    text(frame, "Finding objects in LiDAR scans", 40, 70, 1.45, thick=3)
    text(frame, "Classic geometry in C++17 and ROS 2. No machine learning.", 40, 118, 0.85, GREY, 1)

    camera = cv2.imread(str(image_file))
    points = np.fromfile(scan, np.float32).reshape(-1, 4)[:, :3]
    view = np.full((VIEW_HEIGHT, WIDTH, 3), BACKGROUND, np.uint8)
    draw_points(view, points, point_colours(kind, points, np.fromfile(groups_file, np.int32)))
    if kind == "boxes":
        colour_of_box = {j: CLASS_COLOUR[CLASSES[labels[i]["class"]]] for i, j in match(labels, boxes)}
        for j, box in enumerate(boxes):
            if j not in colour_of_box:
                draw_box(view, VIEW, box, OTHER, 1)
        for j, colour in colour_of_box.items():
            draw_box(view, VIEW, boxes[j], colour, 3)
            draw_box(camera, matrix, boxes[j], colour, 2)
    frame[CAMERA_TOP:VIEW_TOP] = cv2.resize(camera, (WIDTH, CAMERA_HEIGHT), interpolation=cv2.INTER_AREA)
    frame[VIEW_TOP:VIEW_TOP + VIEW_HEIGHT] = view

    bottom = VIEW_TOP + VIEW_HEIGHT
    text(frame, headline, 40, bottom + 60, 1.4, thick=3)
    text(frame, explanation, 40, bottom + 104, 0.9, GREY, 1)
    if kind == "boxes":
        x = 40
        for name, colour in [*CLASS_COLOUR.items(), ("Other or unlabelled", OTHER)]:
            cv2.rectangle(frame, (x, bottom + 128), (x + 20, bottom + 148), colour, -1)
            text(frame, name, x + 30, bottom + 146, 0.75, WHITE, 1)
            x += 60 + cv2.getTextSize(name, cv2.FONT_HERSHEY_DUPLEX, 0.75, 1)[0][0]
        text(frame, "Colours come from KITTI's labels. The detector does not name objects.", 40, bottom + 178, 0.62, GREY, 1)
    return frame


def end_card():
    frame = np.full((HEIGHT, WIDTH, 3), BACKGROUND, np.uint8)
    text(frame, "Checked against", 60, 150, 1.9, thick=4)
    text(frame, "9,164 human-made labels", 60, 220, 1.9, thick=4)
    text(frame, "Labels found with a box that fits", 60, 300, 1.0, GREY, 1)
    rows = [("0-20 m", 58, 77), ("20-40 m", 39, 59), ("40+ m", 18, 12)]  # from the README
    for n, (name, first, final) in enumerate(rows):
        y = 380 + n * 180
        text(frame, name, 60, y + 60, 1.2)
        for k, (value, colour, label) in enumerate([(first, OTHER, "first version"),
                                                    (final, CLASS_COLOUR["Cyclist"], "final version")]):
            top = y + k * 60
            cv2.rectangle(frame, (290, top), (290 + value * 6, top + 46), colour, -1)
            text(frame, f"{value}%  {label}", 306 + value * 6, top + 34, 0.85, WHITE, 1)
    text(frame, "Far away it got worse: one flat plane", 60, 960, 1.05)
    text(frame, "does not fit a road that bends.", 60, 1005, 1.05)
    text(frame, "10-12 ms per scan on a laptop CPU", 60, 1090, 1.05)
    text(frame, "github.com/smitsidapara/lidar-object-detection", 60, 1190, 1.05, CLASS_COLOUR["Car"])
    text(frame, "Data: KITTI (Geiger et al., 2013), CC BY-NC-SA 3.0", 60, 1290, 0.75, GREY, 1)
    return frame


def main():
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    drive, boxes_file, groups, output = map(Path, sys.argv[1:])
    matrix = read_calibration(drive.parent)
    labels, boxes = defaultdict(list), defaultdict(list)
    for row in read_labels(drive / "tracklet_labels.xml"):
        if row["class"] in CLASSES and row["truncation"] not in (2, 3):
            labels[row["frame"]].append(row)
    with open(boxes_file, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            boxes[int(row["frame"])].append({k: float(v) for k, v in row.items()})

    scans = sorted((drive / "velodyne_points" / "data").glob("*.bin"))
    jobs = []
    for seconds, *step in STEPS:
        for _ in range(seconds * FPS):
            scan = scans[len(jobs)]
            n = int(scan.stem)
            jobs.append((*step, scan, drive / "image_02" / "data" / f"{scan.stem}.png",
                         groups / scan.name, labels[n], boxes[n], matrix))

    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{WIDTH}x{HEIGHT}",
         "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "30", "-preset", "slow", "-pix_fmt", "yuv420p", "-r", "30",
         "-movflags", "+faststart", str(output)], stdin=subprocess.PIPE)
    with Pool(4) as pool:
        for frame in pool.imap(draw_frame, jobs, chunksize=4):
            ffmpeg.stdin.write(frame.tobytes())
    for _ in range(END_SECONDS * FPS):
        ffmpeg.stdin.write(end_card().tobytes())
    ffmpeg.stdin.close()
    if ffmpeg.wait():
        sys.exit("ffmpeg failed")
    print(f"Saved {output}")


if __name__ == "__main__":
    main()
