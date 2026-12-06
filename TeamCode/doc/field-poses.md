# BIOBUZZ field landmarks

`autonomous/paths/FieldLandmarks.java` stores the nominal field references below.
`FieldPoses.java` in the same package holds shared robot starting poses and waypoints.

## Coordinates

Look down on the field from the primary audience side, with red on the left.
The near-left inside corner is `(0, 0)`; X increases right and Y increases toward
the rear/scoring side. Distances are inches. Pedro headings are radians:
right = 0, rear = pi/2, left = pi, audience = 3pi/2.

The code uses the **141.5 × 141.5-inch inside-wall frame** from the Pedro Pathing Visualizer.
The midpoint is `(70.75, 70.75)`. The Visualizer crops 1.25 inches at each outer edge of the nominal
144-inch tile grid. Interior seams stay 24 inches apart, at 22.75, 46.75, 70.75, 94.75, and 118.75 inches.
[Pedro Pathing Visualizer field configuration](https://github.com/Pedro-Pathing/Visualizer/blob/main/src/config/defaults.ts)

For FTC-centered coordinates in inches, `pedroX = ftcY + 70.75`, `pedroY = 70.75 - ftcX`,
and `pedroHeading = ftcHeading - pi/2`. `PoseLogging` uses the inverse translation and rotation.

The landmarks below are planning values derived from tile seams, nominal game dimensions and CAD.
Edge tiles are trimmed to fit the actual perimeter. Check wall clearances and landmark positions on
the physical field. Literal route waypoints use inside-wall inches, and tile-derived placements use
the seam coordinates above. Distances such as chassis dimensions and wall clearances are in physical inches.

## Landmarks

| Constant | X | Y | Reference / derivation |
| --- | ---: | ---: | --- |
| `HIVE_FRAME_CENTER` | 70.75 | 70.75 | Fixed structure at field center |
| `RED_GARDEN_CENTER` | 11.5 | 1 | A1; midpoint of 23 x 2 strip |
| `BLUE_GARDEN_CENTER` | 130 | 140.5 | F6; opposite Garden |
| `RED_LOADING_ZONE_CENTER` | 5.5 | 106.75 | A5; half of 11-inch depth, row 5 midpoint |
| `BLUE_LOADING_ZONE_CENTER` | 136 | 34.75 | F2; opposite Loading Zone |
| `FLOWER_AUDIENCE_RIGHT_WALL_ANCHOR` | 94.75 | 0 | D/E seam at audience wall |
| `FLOWER_REAR_LEFT_WALL_ANCHOR` | 46.75 | 141.5 | B/C seam at rear wall |
| `FLOWER_PARK_LEFT_WALL_ANCHOR` | 0 | 46.75 | Row 2/3 seam at red side wall |
| `FLOWER_BLUE_RIGHT_WALL_ANCHOR` | 141.5 | 94.75 | Row 4/5 seam at blue side wall |

Left/right always mean audience-view left/right. Alliance partners are related
by a **180-degree rotation** `(x, y) -> (141.5 - x, 141.5 - y)`.
For a robot pose, also add pi to the heading and wrap it to one revolution.

## Using these references

Every landmark has a placeholder heading of zero. Choose a robot heading and
offset the reference for chassis clearance and mechanism reach in each path.
The Garden strips and Loading Zones are too shallow to treat their centers as
generic robot-center targets. Flower anchors mark the wall attachment, so measure
the ring center and intake/scoring offset before choosing a Flower drive pose.
Flower intake approaches use a 12.8843-inch robot-center distance from the wall, taken from the tested
Two Tip Plus side Flower endpoint. This is about 4.70 inches from the front of the chassis when square to the wall.

The frame occupies the center of the field; its nominal width/depth are
49.46 x 38.95 inches. `HIVE_FRAME_CENTER` is not a waypoint through the structure.
CELLS tip during play, so their openings and AprilTags are not fixed field poses.
Use the raised CELL targets below only when the selected CELL is fully up.

## Raised CELL aiming targets

Each coordinate assumes that specific CELL is fully raised, with the opposite
damper compressed. These are shooting references, not robot drive destinations.
Audience/rear identify the two ends of each HIVE; rear is the official scoring side.

| Constant | X | Y |
| --- | ---: | ---: |
| `RED_HIVE_AUDIENCE_CELL_UP_AIM` | 58 | 54.95 |
| `RED_HIVE_REAR_CELL_UP_AIM` | 58 | 86.55 |
| `BLUE_HIVE_AUDIENCE_CELL_UP_AIM` | 83.5 | 54.95 |
| `BLUE_HIVE_REAR_CELL_UP_AIM` | 83.5 | 86.55 |

`HIVE_CELL_UP_AIM_HEIGHT_INCHES` is **59.5 inches above the tiles**.
Pedro `Pose` holds the horizontal X/Y projection only; its heading is not height.

Figure 9-10 gives a 25.5-inch HIVE centerline separation, so the
X coordinates are 12.75 inches to either side of the field center. The official STEP CAD v26-27.2
contains a raised red audience CELL. The midpoint of the inner opening boundary's
bounds on its front rib is about 15.82 inches toward the audience from the frame
center, at about 59.47 inches high. Using a 15.8-inch horizontal offset gives Y = 54.95 and
height = 59.5. The other raised targets follow the structure's symmetry about
the centered frame. These are calculated nominal targets, not published Pedro
coordinates or calibrated shot solutions. Each HIVE has only one raised CELL
at a time; choose the active end before aiming.

## Official sources

Verified November 8, 2026:

- [BIOBUZZ ARENA, TU06](https://ftc-resources.firstinspires.org/ftc/archive/2027/game/manual-09):
  section 9.2 (nominal field/tiles), figures 9-2 through 9-5 (zones/grid),
  section 9.6 and figure 9-8 (frame and moving Hives).
- [Event Field Setup Guide, V1.0](https://ftc-resources.firstinspires.org/ftc/archive/2027/field/eventfieldguide):
  sections 7 (trimmed tiles), 8.3-8.4 (Loading Zones/Gardens),
  9 (centered frame), and 10 (Flower mounts).
- [Field CAD and acceptance resources](https://ftc-resources.firstinspires.org/ftc/archive/2027/field)
  for checking dimensions against the actual field.
- [Official STEP CAD, v26-27.2](https://ftc-resources.firstinspires.org/ftc/archive/2027/field/field-cad-step):
  raised red audience CELL opening, front `am-5866-red: Red Goal Rib` inner boundary.
  The CAD's vertical Y and audience-facing Z axes are converted to height and Pedro Y.
