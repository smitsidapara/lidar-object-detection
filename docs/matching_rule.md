# How results are measured

Written on 30 December 2026, before any result on real data was seen.

**Drives.** Settings are chosen on drive 0005 only. Results are reported on drives 0009, 0051, 0084 and 0091.

**Which labels count.** Labels with truncation 0 or 1, so the object is at least partly in the camera image, in frames that have a LiDAR scan. Classes: car (KITTI's Car and Van), pedestrian (Pedestrian and Person (sitting)) and cyclist. Other classes, such as trucks and trams, are left out. Labels of hidden objects count too, so the numbers are not made to look better.

**When a label is found.** The centre of a box in the same frame lies close enough to the centre of the label, measured on the ground:

| Class | Limit |
|---|---|
| Car | 2 m |
| Pedestrian, cyclist | 1 m |

The LiDAR only sees the side of a car that faces it, so the centre of a correct box can be more than a metre too close. That is why the limit for cars is 2 m. People are much smaller, so theirs is 1 m.

Each box and each label is used at most once. The closest pairs are matched first.

**Distance.** From the LiDAR to the centre of the label on the ground: 0-20, 20-40 and 40+ m.

**Extra boxes.** Boxes inside the camera's view (40 degrees to each side) without a label. They are not called false alarms, because walls, bushes and poles are real objects and KITTI does not label every object.

## Added later: does the box fit?

Added on 30 December, after seeing drive 0005 but before running any report drive. On 0005 the baseline "found" 90% of the labels, which looked too good. It makes about 200 boxes per scan, so there is often one near a label by luck.

So a second number is reported next to the first one: labels that are found **and** whose box overlaps the label by at least 0.3, seen from above. Overlap is the shared area divided by the area of both together. The limit is low on purpose, because the LiDAR often sees only one side of an object. The first rule did not change.
