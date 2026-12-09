# HuskyLens AprilTag mapping

Training recorded on October 13, 2026. This mapping reflects the tags taught
on the team's original HuskyLens, not an assumed training order.

Use the **HuskyLens learned ID** in `hasHuskyLensTag(id)` and
`getHuskyLensTag(id)`. The `id` in returned detections and telemetry is also
the learned ID. The official AprilTag ID is the number on the field tag.

| Official AprilTag ID | HuskyLens learned ID | Cell |
| --- | --- | --- |
| 42 | 1 | Blue, opposite audience |
| 43 | 2 | Blue, opposite audience |
| 44 | 3 | Blue, opposite audience |
| 45 | 4 | Blue, opposite audience |
| 30 | 5 | Red, opposite audience |
| 31 | 6 | Red, opposite audience |
| 32 | 7 | Red, opposite audience |
| 33 | 8 | Red, opposite audience |
| 34 | 9 | Red, audience side |
| 35 | 10 | Red, audience side |
| 36 | 11 | Red, audience side |
| 37 | 12 | Red, audience side |
| 38 | 13 | Blue, audience side |
| 39 | 14 | Blue, audience side |
| 40 | 15 | Blue, audience side |
| 41 | 16 | Blue, audience side |

For example, `robot.vision.hasHuskyLensTag(1)` checks for official tag 42.
`robot.vision.getHuskyLensTag(1)` returns its latest detection or null if absent.

This file is a reference only; the code does not load it. If the sensor is
retrained or replaced, verify the learned IDs and update this mapping.

## Measure the detection range

Select **Tests → HuskyLens Range Test** and configure the device as `huskylens`
on its hub I2C bus. In INIT, use gamepad 1 X/B to choose Red/Blue and D-pad
down/up to choose Close/Far. Place the robot at the indicated TeleOp corner
with the back toward the end wall and a one-inch gap from both walls.

After START, drive with gamepad 1 and hold LB for half-speed translation.
Choose the Cell you are testing with gamepad 2 X/B for Red/Blue and D-pad
down/up for Audience/Rear. The turret tracks that Cell while driving.
Tip that Cell up, stop at a point, wait for **Turret: Locked**, and press
gamepad 1 A to sample for one second. Try different positions and headings.
The tester saves stationary points including successful reads with zero
matching tags, so you can mark the boundary of the useful range.

CSV files are written after each point to `/sdcard/FIRST/huskyLensRange/` on
the Control Hub. Each point records Pedro X, Y, heading, distance to the Hive
frame center, target Cell, total and matching reads, largest matching tag
width, and observed learned IDs. Matching counts are per read, even if several
tags from the target Cell are visible at once.
