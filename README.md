# LiDAR Object Detection

[![tests](https://github.com/smitsidapara/lidar-object-detection/actions/workflows/tests.yml/badge.svg)](https://github.com/smitsidapara/lidar-object-detection/actions/workflows/tests.yml)

Finds cars, people and cyclists in LiDAR scans with classic geometry in C++17, without machine learning, and shows them live in ROS 2.

![Demo: camera view above, LiDAR scan below, from raw points to boxes](docs/demo.gif)

[Full 36 s demo video](docs/demo.mp4), KITTI drive 0051 in real time. Box colours come from KITTI's labels. The detector itself does not name objects.

## Results

**Up to 20 m away, it finds 77% of the labelled objects with a box that fits, up from 58% for a simple baseline.** One scan takes about 10-12 ms, and a new one arrives every 100 ms.

Share of KITTI's hand-made labels that are found **with a box that fits** (overlap of at least 0.3, seen from above):

| Distance | Baseline | Final |
|---|---|---|
| 0-20 m | 58% (1936/3323) | **77%** (2550/3323) |
| 20-40 m | 39% (1458/3701) | **59%** (2168/3701) |
| 40+ m | **18%** (383/2140) | 12% (248/2140) |
| All | 41% (3777/9164) | **54%** (4966/9164) |

| Class, all distances | Baseline | Final |
|---|---|---|
| Car | 47% (3507/7418) | **56%** (4122/7418) |
| Pedestrian | 13% (182/1388) | **37%** (519/1388) |
| Cyclist | 25% (88/358) | **91%** (325/358) |

| | Baseline | Final |
|---|---|---|
| Labels with a box centre close enough, any box size | 71% (6520/9164) | 71% (6512/9164) |
| Extra boxes per scan in the camera's view | 55.0 | 32.8 |
| Median time per scan, by drive | 1.6-2.3 ms | 9.9-12.2 ms |

Measured on 1604 scans from drives 0009, 0051, 0084 and 0091. The settings were chosen on drive 0005 only. Times are from a laptop, one CPU thread, without reading the file. A new scan arrives every 100 ms.

**Why two measures?** By centre distance alone, both versions find 71%. But the baseline makes so many boxes that one is often near a label by luck. The overlap shows whether the box is really on the object. The centre rule was written before any results. The overlap was added after seeing drive 0005, before running the four report drives. Details: [matching rule](docs/matching_rule.md).

Extra boxes are not all mistakes: walls, bushes and poles are real objects, and KITTI does not label everything.

## Method

1. **Ground:** RANSAC tries 100 planes through three random points and keeps the one with the most points on it. Planes that are too steep or at the wrong height are skipped, so a wall cannot win.
2. **Groups:** points closer than 0.7 m belong together, and so do their neighbours. A voxel grid in a hash map finds the neighbours without comparing all points.
3. **Boxes:** each box is turned in steps of 2 degrees until the points lie closest to its sides. Groups that are too small, too tall or too long are dropped.

The baseline uses a fixed ground height, fixed 4 x 4 m squares and boxes that never turn.

![The same drive live in RViz](docs/rviz.png)

*The same drive live in RViz.*

## Limitations

- **Beyond 40 m the final version is worse than the baseline.** One plane does not fit a road that bends, and the error grows with distance. With a flat ground and everything else unchanged, 53% of the far labels have a box centre close enough, against 41% with RANSAC. Closer than 40 m, RANSAC is better. A separate plane for far points is the next step. It was not added here, because this was only seen on the report drives.
- People close to other people or objects are merged into one box.
- The LiDAR sees only one side of an object, so boxes are often too short.
- Far objects have few points, and groups with fewer than 10 are dropped.
- The detector finds objects but does not say which class they are. The classes above come from the labels.
- Neighbouring scans are very similar, so 9164 labels are far fewer independent examples.

## Setup (Ubuntu 24.04, ROS 2 Jazzy)

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
colcon test && colcon test-result --verbose
python3 -m unittest discover tests
```

Or with Docker, which also runs the tests: `docker build -t lidar-object-detection .`

## Run

```bash
# About 7 GB of downloads. Only the scans and labels are kept.
tools/download_drives.sh 0005 0009 0051 0084 0091
DRIVE=$PWD/data/2011_09_26/2011_09_26_drive_0051_sync

# Live in RViz. Add baseline:=true for the first version, or group_distance:=0.5 to try a setting
ros2 launch lidar_object_detection demo.launch.py drive:=$DRIVE

# Record the scans and boxes while it runs
ros2 bag record -o data/my_bag /points /objects

# All scans to a CSV file, with the time per scan. Add --baseline for the first version
ros2 run lidar_object_detection detect_drive $DRIVE outputs/final_0051.csv

# Compare with the labels. Give several DRIVE:CSV pairs to add them up
python3 tools/evaluate.py $DRIVE:outputs/final_0051.csv

# Make the demo video. Needs numpy, OpenCV and ffmpeg
CAMERA=1 tools/download_drives.sh 0051
ros2 run lidar_object_detection detect_drive $DRIVE outputs/final_0051.csv --save-groups outputs/groups_0051
python3 tools/make_demo.py $DRIVE outputs/final_0051.csv outputs/groups_0051 docs/demo.mp4
```

## Related projects

- [monocular-adas-perception](https://github.com/smitsidapara/monocular-adas-perception): distance and time-to-collision from a single camera
- [aeb-test-bench](https://github.com/smitsidapara/aeb-test-bench): tests emergency braking with the measured camera errors
- [drive-video-search](https://github.com/smitsidapara/drive-video-search): finds moments in driving video by text, distance and time-to-collision

## Credits

Data, including the images shown here: [KITTI Vision Benchmark Suite](https://www.cvlibs.net/datasets/kitti/) (Geiger et al., 2013), CC BY-NC-SA 3.0.

## License

The code is under the [MIT License](LICENSE). KITTI data and the images and videos made from it stay under the KITTI license above.
