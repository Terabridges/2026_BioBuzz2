# Context for AI assistants

Read this first when working in this repo. It records the game, the robot, the team's strategy, and how the
code fits together, so a new session doesn't have to rediscover them. **Keep it current:** when you change
hardware names, mechanisms, controls, architecture, or learn a new game fact, update the matching section.

Last full review: 2026-11-07, against `feature/Shooting` (`ad5d77c`), with drive code from `dev` (`53538c1`).
`dev` was merged into `feature/Shooting` on 2026-11-10 (merge commit `0251b8c`); see section 13.
MainTeleOp was rebuilt for the new control layout on 2026-11-15 (sections 8 and 9).

---

## 1. Team and season

- **Team:** Terabridges, FTC team **18603**.
- **Season:** **BIOBUZZ** (2026–2027). Kickoff was September 12, 2026.
- **This repo** (`C:\Code\2026_BioBuzz2`) is the current season's robot code.
- **Last season's repo** is `C:\Code\TeraBridges\2025_Decode` (GitHub `Terabridges/2025_Decode`, DECODE
  2025–2026). **Branch `VF3LIX` has the most current code.** It's for reference only: DECODE also used ~3 in.
  balls (Artifacts) with a shooter and turret, so its patterns can help. Don't edit it unless asked.
  (`C:\Code\2025-decode` is a different team's repo, not ours.)
- How the user wants things explained can change from session to session; they'll say. They usually build
  big features step by step, so implement only the piece asked for.

## 2. The game (BIOBUZZ presented by RTX)

BIOBUZZ is part of the FIRST CANOPY season, with a bee-and-pollination theme. The user supplied this summary on
2026-11-07, compiled from a Competition Manual excerpt (Section 8, Game Overview V1) and secondary sources
(Studica, league recaps). **FIRST changes the rules through Team Updates, so check the latest Competition
Manual before relying on exact points or rule wording.**

### Alliances, elements, and match timeline

- Two alliances of two teams each.
- **Pollen:** 40 per match, plastic balls about 3 in. across, similar to DECODE Artifacts. Either alliance
  can score them.
- **Nectar:** 8 red and 8 blue per match, alliance-colored balls. The Limelight detector classes
  `red nectar` and `blue nectar` (`DetectedBall.BallType.RED/BLUE`) are these.
- **Timeline:** 30 s autonomous, then an 8 s transition, then 2:00 driver-controlled. The last 60 s
  is when the Flowers open.

### Field elements

Field diagrams from the user (2026-11-08): the AprilTag layout by Cell, and the tile grid seen from the
audience (bottom). Each tile is 24 in.

![AprilTag layout: red and blue scoring/audience tag IDs and which Cell each points to](images/biobuzz-apriltag-layout.png)

![Field grid: columns V–Z and rows 1–5, audience at the bottom](images/biobuzz-field-grid.png)

- **Hives: one per alliance** (corrected by the user on 2026-11-08; an earlier note said four). Each is a
  **two-Cell hive on a pivot** at the field center: in the field diagram, the two red shapes are the two Cells
  of the red hive, and the two blue shapes are the Cells of the blue hive. Robots launch elements into the
  **upward-facing Cell**. When enough weight lands, the hive **tips**, which flips it so the other Cell faces
  up, and the cycle repeats. **Launching into the upward Cell is the only legal way to tip a hive.**
  - **8 Pollen tips a hive.** Nectar adds weight too, so a mix of Pollen and Nectar can also tip it. We only
    shoot Pollen, so plan on 8 Pollen per tip, which is two full loads of 4.
  - **Close and far Cells:** a hive's two Cells sit one toward the audience (close) and one away from it (far),
    up/down in the field diagram. Exactly one faces up at a time; tipping swaps them. In the team frame
    (section 8) the two Cells have about the same x and differ in y.
  - **AprilTags: 4 per Cell, 8 per hive, family 36h11.** A Cell's tags are **visible only when that Cell faces
    up** (open). A tipped-down Cell can't be scored, and its tags can't be seen. The SDK puts a cluster's origin
    at the center of the Cell opening. The tags **move** with the hive, so the SDK warns they can't be used for
    field localization.
  - **Tag IDs by Cell** (user's field diagram; matches [huskylens-tags.md](huskylens-tags.md)):

    | Alliance | Far Cell ("scoring" tags) | Close Cell ("audience" tags) |
    | --- | --- | --- |
    | Red (left of center, seen from the audience) | 30–33 | 34–37 |
    | Blue (right of center) | 42–45 | 38–41 |

  - **Field grid:** 6×6 tiles, **24 in. each**. Columns V–Z are the tile seams from the audience's left to
    right; rows 1–5 are the seams from the audience side up. The hives span roughly columns W–Y, rows 2–4.
  - **Red ↔ blue:** blue positions should be red mirrored across x = 72 (`x → 144 − x`,
    `heading → π − heading`, y unchanged), so a close Cell stays close. Confirm against the official field
    drawing before relying on it: the wall zones in the diagram look 180°-rotated instead.
  - Exact field coordinates of the Cells are **not known yet**. Measure the two red Cells and mirror them for
    blue.
  - Each tip unlocks one more Nectar from that alliance's staging area. A human player brings it in through
    the **Loading Zone**, by hand with no tools. Below 60 s, all remaining Nectar can come in at once.
  - When a hive tips, spilled elements must reach the floor before anyone collects them.
- **Flowers (4):** open for scoring in the **final 60 s**. Ownership works like king of the hill: the alliance
  whose Nectar is **top-most** in a Flower owns it and earns points for every Pollen and Nectar in it, no
  matter who placed them. The alliance with the **bottom-most** Nectar gets a 5-point bonus. Elements enter
  only through the top ring. Only Pollen (not Nectar) can be removed from the bottom of the middle ring.
- **Garden:** a lower-value zone worth 1 point per element.
- **Loading Zone:** where the human player feeds in Nectar, and where robots park.
- The auto framework names starting regions **Garden side** and **Loading side** of the alliance wall.
  These are the team's own labels, not official names.

### Scoring

| Action | Points |
| --- | --- |
| Hive tip | **20** |
| Pollen or Nectar left in an upward-facing Cell at match end | 2 each |
| Pollen or Nectar in an owned Flower | 2 each |
| Bottom-Nectar bonus in a Flower | 5 |
| Pollen or Nectar in the Garden | 1 each |
| Leave (auto) | 3 |
| Park in the Loading Zone (end of auto, and again at end of match) | 5 each time |

### Ranking points

- Win: 3 RP. Tie: 1 RP.
- **Pollinator RP:** 1 RP for **4 hive tips**, and a second RP for **7 tips**.
- 1 RP for **16 combined leave and park points** across the alliance.

### Rules that shape our code

- **A robot can control at most 4 scoring elements at once.** Hoarding to deny opponents is a major foul.
  `Spinner`'s ball count is clamped to 0–4, so intake logic should stop or refuse a 5th ball.
- Nectar entering a Flower before the last 60 s is a major foul per element.
- In auto, robots can use sensors to collect Pollen (including from Flowers) and launch into their hive.

## 3. Strategy

- **The only way we score is by shooting Pollen to tip the hive.** The robot picks up Pollen and shoots it.
  Don't propose mechanisms, autos, or features for other scoring methods unless asked. Most of a match is a
  launching race for tips, and tips also drive the Pollinator RPs (4 and 7 tips).
- Points we can still get without other mechanisms: leave in auto (3), park in the Loading Zone at the end of
  auto and of the match (5 each), and Pollen left in our upward-facing Cell at the end (2 each).
- **Shoot only at our own alliance's hive, never the other alliance's** (user, 2026-11-08).
- **Shoot only at the open (upward-facing) Cell.** You can't shoot into a Cell that's tipped down. The open
  Cell swaps between close and far after each tip, so the turret has to know which Cell is up and aim there.
- **Turret aiming uses odometry, not vision.** The Pinpoint always knows the robot's field pose, and the
  turret angle is computed from that pose and the hive's location. The math is in `TurretAim` (section 8,
  Turret), and `OuttakeControl` aims the turret with it every loop in MainTeleOp.
- **Which Cell to aim at depends on which half of the field the robot is on** (user, 2026-11-08): you can't
  shoot the far Cell from the audience half or the close Cell from the far half, so the aim switches at
  y = 72 (with a band) **even if that Cell is tipped down**. This is mostly for auto.
- **The HuskyLens tells us which Cell is open** (mostly an auto feature; the user doesn't plan to use it in
  TeleOp). A Cell's 4 AprilTags are only visible when it faces up, so
  if the HuskyLens sees a Cell's tags, that Cell is open and is the target. The odometry aim point is that
  Cell's field position. The HuskyLens picks the target; it does **not** steer the turret directly.
- **The Limelight is for finding Pollen** on the floor (neural detector), for auto-intake and driving to
  Pollen.

## 4. Repo, branches, and workflow

- **Git flow:** `feature/*` → `dev` → `main`. Do work on a feature branch, merge it into `dev` with a PR, and
  only merge `dev` into `main` when it's competition-ready.
- **Never commit or push unless the user asks.** Never add Claude co-author or "Generated with" lines to
  commits or PRs.
- The user mostly works on **`feature/Shooting`**. `dev` was merged into it on 2026-11-10 (see section 13).
- Other remotes: `upstream` is the official FtcRobotController, and Pedro Quickstart history is merged in.
- Branch names you'll see: `feature/AutoIntake`, `feature/AutoSetup`, `feature/intakeSensors`,
  `feature/huskylens`, `feature/teleOpWork2`, `feature/summerBot`, and others.

### Build, deploy, and tests

- Android Studio / Gradle project. Team code lives in the `TeamCode` module. **Don't edit
  `FtcRobotController/`.** Copy samples out of it instead.
- **FTC SDK 12.0.0** (see `build.dependencies.gradle`). Gradle 9 / AGP 8.13.
- **Deploy with Sloth hot reload:** the `deploySloth` task. When it finishes, `pushRobotConfigXml` runs and
  pushes `TeamCode/src/main/res/xml/ivy_config.xml` to `/sdcard/FIRST/` on the Control Hub through `adb`.
- **Unit tests** are local JVM tests in `TeamCode/src/test/java`:

  ```bash
  ./gradlew :TeamCode:testDebugUnitTest
  ```

  `returnDefaultValues = true` stubs out android.* calls. The tests cover Rates, the auto framework,
  FollowerManager handoff, and mechanism stop/shutdown, plus the drive backends and DriveControl.
- **CI:** `.github/workflows/tests.yml` runs the unit tests on every PR, and on pushes to `master`. This
  repo uses `main`, so the push trigger never fires. The other workflows (mistake-PR, reopen) only run in
  `Pedro-Pathing/Quickstart` and do nothing here.

### Libraries

| Library | Used for |
| --- | --- |
| Pedro Pathing (`revhub` 3.0.1, `tuning` 1.0.1) | Follower, Pinpoint localizer, mecanum drivetrain, **Foresight** path-following algorithm, autotuners |
| FTCLib core 2.1.1 | `PIDFController` for the flywheel |
| Panels / Sloth (`com.bylazar`, `dev.frozenmilk`) | `@Configurable` live-tunable `public static` fields, `JoinedTelemetry` (Panels + Driver Station), hot reload |
| PsiKit 0.2.0 (`org.psilynx.psikit`) | `Logger.recordOutput(key, value)` logging (AdvantageScope style) |
| StateFactory 0.3.9 | State machine library. Imported but not used yet |

Pedro's API here is the newer 3.x style: `follower.pose()`, `follower.manual(...)`, `ManualDrive.fieldCentric`,
`ManualDrive.driveOrHold`, `Pose.zero()`, and `pose.x()/y()/heading()` as methods. Older Pedro examples use
different names (`getPose()`, `setTeleOpDrive`), so check before copying them.

## 5. Hardware map (`ivy_config.xml`, robot "Ivy")

Use these exact names in `hardwareMap.get(...)`. This table is from `feature/Shooting`.

| Name | Type | Hub / port | Owner class |
| --- | --- | --- | --- |
| `front_left` | goBILDA motor | Expansion 0 | drive |
| `back_left` | goBILDA motor | Expansion 1 | drive |
| `front_right` | goBILDA motor | Control 0 | drive |
| `back_right` | goBILDA motor | Control 1 | drive |
| `transfer` | goBILDA motor | Expansion 2 | `Transfer` |
| `spinner` | goBILDA motor | Control 2 | `Spinner` (intake roller) |
| `flywheel` | goBILDA motor | Control 3 | `Shooter` |
| `ramp_left`, `ramp_right` | servos | Control 0, 1 | `Ramp` |
| `turret_left`, `turret_right` | servos (paired) | Control 2, 3 | `Turret` |
| `blocker` | servo | Control 4 | `Transfer` |
| `hood` | servo | Control 5 | `Shooter` |
| `light_left`, `light_right` | servo-driven lights | Expansion 0, 1 | `Lights` |
| `distance_1`..`distance_4` | digital (beam-break style) | Expansion digital 0, 2, 4, 6 (fixed 2026-11-17; was 1, 3, 5, 7) | `Spinner` |
| `turret_left_analog` | analog input (servo encoder) | Expansion analog 0 | `Turret` |
| `pinpoint` | goBILDA Pinpoint | Control I2C 1 (confirmed; XML `bus="1"`) | Pedro localizer, field-centric heading |
| `limelight` | Limelight 3A (Ethernet over USB) | — | `Vision` |
| `huskylens` | HuskyLens (I2C) | **not in the XML** | `Vision`, loaded with `tryGet`, so it's optional |

**The flywheel is two motors wired to the same port** (Control 3), so the config and code have one `flywheel`. The
Pinpoint is on I2C port 1 (from `dev`'s XML).
`summerbot_config.xml` is for the old summer test bot (different motor names). Don't use it.

## 6. Code layout

Package root: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` (layout rules are in
[teamcodeOrganization.md](teamcodeOrganization.md)).

```text
actions/       Action interface (start/update/isFinished/stop), nonblocking; StateMachines.java is an empty stub
autonomous/
  framework/   AutoCatalog, AutoMenu, AutoConfig, AutoContext, AutoRoutine, Alliance, StartSide
  paths/       FieldPoses (only TEST_START so far); path classes go here
  routines/    DoNothingRoutine (the only routine so far)
config/        empty for now; meant for robot-wide names, limits, and setpoints
control/       gamepad → subsystem mapping, one Control per mechanism (drive, intake, outtake, vision)
opmodes/
  teleop/      MainTeleOp
  autonomous/  BaseAutoOpMode, SelectableAutoOpMode, SelectableAuto ("Auto Select")
  tests/       calibration and diagnostic OpModes
pedro/         Constants (follower config), FollowerManager, Tuning plus autotune procedures
subsystems/    Robot, Subsystem, and drive/, intake/, outtake/, vision/
utility/       Utility.clamp, EdgeDetector, AbsoluteAnalogEncoder, driveUtility/ (Rates, PoseLogging), visionUtility/
```

## 7. Architecture and conventions

- **`Subsystem` interface:** `init()`, `update()`, and the defaults `stop()` and `logPsiKitData()`.
- **Pending-write pattern:** public methods (`setRampPos`, `openBlocker`, `setTargetRPM`, `turnTurretLeft`,
  and so on) only store a target and maybe set a `...Changed` flag. **Hardware is written only in
  `update()`.** Servos are written only when their value changed, to save loop time. Follow this pattern in
  new subsystems.
- **`Robot`** holds `intake`, `outtake`, `vision` and calls `init/update/stop/logPsiKitData` on all of them.
  `Intake` = `Ramp` + `Spinner` + `Transfer`. `Outtake` = `Shooter` + `Turret` + `Lights`.
  Call `robot.toInit()` at **Start**, not at Init, so nothing moves during Init.
- **`Control` classes** (`update()`, `addTelemetry(t)`) turn gamepad input into subsystem commands.
  OpModes stay thin: build `Robot`, build the Controls, then loop `controls → robot.update() → drive`.
- **Buttons** use `EdgeDetector`, which fires a `Runnable` on the rising (or falling) edge. It's a
  `Consumer<Boolean>` with optional rising and falling Runnables, `update(boolean)` (same as `accept`), and
  public `wasPressed`. `OuttakeControl` uses a `connect(supplier, runnable)` list.
- **Stopping safely:** `stop()` methods use `try/finally` so one failing motor doesn't stop the others
  from being zeroed. Some OpModes catch `RuntimeException` in `start/loop`, call `stop()`, and rethrow.
  **`MainTeleOp` no longer does** (the user had it removed, 2026-11-19); its `stop()` keeps the `try/finally`.
  Matt's `b423d61` wrapped MainTeleOp's `init()` in one; the 2026-11-21 merge into `feature/shootOnTheMove`
  left it out to match the user's request (its job was to stop a half-initialized drive if `init()` threw).
- **Tunable values:** `@Configurable` classes expose `public static` fields to Panels. Static fields
  **persist between OpModes** in the same app session. For example, `Shooter.stop()` deliberately resets
  `flywheelTargetRPM` for this reason.
- **`Vision` is a singleton** (`Vision.getInstance(hardwareMap)`, a static instance). It keeps the first
  `HardwareMap` it was given.
- Code style: sections marked `//---------------- Hardware ----------------` and so on, with private
  "core" methods that write hardware. Comments explain units and *why*.

## 8. Mechanisms

### Drive

- **`Drive` interface:** `robotCentric(forward, right, turn)` and `fieldCentric(...)`. **Positive values
  mean forward, right, and clockwise.**
- **`DriveManager(Backend.DIRECT | Backend.PEDRO)`** owns one drivetrain per OpMode.
  `start(map, resumeFromAuto)` → `update()` → `stop()`. The `drive()` method returns the active `Drive`.
  Since Matt's commit `b423d61` (2026-11-21) it can also be split: `initialize(map, resumeFromAuto)` at INIT
  (builds the follower, so a fresh **Pinpoint calibrates while the robot sits still during INIT**) and `start()`
  at START (starts manual driving). `start(map, resume)` does both. **MainTeleOp uses the split**, so without
  auto the robot must be in the start corner **before INIT**, not just before START. `update()` does nothing
  until `start()`.
  - `DirectDrive` mixes mecanum wheel powers itself. Field-centric reads only the Pinpoint heading.
  - `PedroDrive` sends `follower.manual(...)`. Pedro's convention is **left and counterclockwise
    positive**, so `PedroDrive` negates `right` and `turn`. It also has `driveOrHold*`, which holds position
    when the sticks are released.
- **`DriveControl`** runs the sticks through `Rates` (Betaflight-style expo curve; center rate 0.7, expo 0.4,
  turn center 0.375, deadzone 0.01). Left stick moves, right stick X turns, and **slow mode (×0.5) is on while
  LB is held**; it only slows driving, turning keeps its speed (`slowTurnScale` = 1.0; user, 2026-12-01). **Turning is scaled to a max of 0.8** at full stick (`maxTurn`, scaled not clipped; user, 2026-12-01). There's no field-centric button for now. `toggleFieldCentric()` and `toggleSlowMode()` still
  exist for the test OpModes that override `updateButtons()` with their own buttons.
- **Blue flips field-centric 180°** (user, 2026-12-01): the blue driver stands rotated 180° from the red
  driver (red faces forward from the left side of the field as drawn), so on blue `DriveControl` negates
  field-centric forward and right (turn unchanged). `setFieldCentricFlipped(bool)`; MainTeleOp sets it at
  Start and when gamepad 2 Start switches the alliance. Robot-centric is unaffected. Test Shot and the Shot
  Data Collector don't flip it.
- `MainTeleOp` uses the `PEDRO` backend (aiming needs the pose), **rates off** (`USE_RATES = false`: linear sticks with
  the same deadzone and max output), **field-centric** (`START_FIELD_CENTRIC = true`), and resumes the
  autonomous pose. Without one, it sets the corner start pose **(8.58, 9.19) heading 90°** at Start:
  `AUDIENCE_LEFT_CORNER_START` plus `RobotGeometry.wall` (1 in.) on both axes, the same as a red close reset.
  All four corners since 2026-12-02 (`startPose()`): in INIT gamepad 2 Start picks the alliance and X / A pick
  close / far (`startFar`, a `private static` remembered like the alliance; the same buttons reset the pose
  during the match, with separate EdgeDetectors). Blue mirrors red across x = 72, far mirrors close across
  y = 72 (heading −90°, facing the audience), so the defaults equal `FieldPoses.allianceCorner`: red close
  (8.58, 9.19), blue close (135.42, 9.19), red far (8.58, 134.81), blue far (135.42, 134.81). Init telemetry
  shows the corner and pose. Before that every TeleOp without auto got red close, so on blue the turret aimed
  from the wrong spot, and in a far corner field-centric and the turret were also 180° off, until a reset.
  Field-centric itself doesn't care about the corner: stick forward is field +x (away from the red driver at
  the left wall), flipped to −x on blue, and the robot's heading comes from the pose.
  Test Shot and the Shot Data Collector still use the corner without the gap, (7.58, 8.19). `DriveManager.follower()` gives the Pedro follower for reading and resetting the pose (PEDRO
  backend only), and `resumedFromAuto()` says whether the pose came from autonomous.
- `Robot` doesn't own a drive any more (only the `(HardwareMap, Telemetry)` constructor). The old `Drive`
  subsystem class and `Drive2_0` are gone.
- The **Shot Data Collector** doesn't use `DriveManager`: it keeps its own `FollowerManager` (so it can set
  a start pose) and drives through `new PedroDrive(follower)` with `DriveControl(drive, gamepad1, true, false)`,
  the same pattern as `IntakeDriveHoldTest`.
- Motor directions: left side FORWARD, right side REVERSE. **Float, not brake** (user, 2026-11-21): Pedro
  `manualBrakeMode` false (TeleOp; path following is always float) and `DirectDrive` FLOAT. **The drive motors
  have no encoders**, so both backends use `RUN_WITHOUT_ENCODER` (Pedro never sets a mode; the SDK resets
  motors to it before each OpMode). With float, gamepad 2 Y's 0.5 s IMU hold coasts rather than stops, so
  press it only once the robot is still.

### Pedro and localization (`pedro/`)

- `Constants.create(hardwareMap)` builds a `Follower(PinpointLocalizer, Mecanum, Foresight)`.
  Pinpoint pod offsets are x -6.34 in. and y -2.60 in., goBILDA 4-bar pods, both pods reversed, units in
  inches. The Foresight gains and max velocities (forward about 84.9 in/s, strafe about 69.0 in/s) come from
  the autotuner.
- **`FollowerManager`** is the only class that updates or stops a follower. When a competition auto
  stops cleanly it calls `handoffToTeleOp()`. TeleOp then calls `FollowerManager.forTeleOp(map)`, which
  takes that follower (and its pose) once, if the `HardwareMap` matches, and restores the motor settings.
  Otherwise it creates a fresh follower. Init-only runs, failed runs, and path tests never hand off.
- **Team field frame (Pedro, agreed 2026-11-08):** inches on a 0–144 field, heading in radians,
  counterclockwise positive, 0 = +x. **(0, 0) is the audience-side corner on the left (seen from the audience);
  +x runs right along the audience wall and +y runs away from the audience.** This is Pedro's usual
  orientation. The diagram's grid lines map as V/W/X/Y/Z → x = 24/48/72/96/120 and rows 1–5 → y = 24…120, so
  the field center is (72, 72). Pedro itself only tracks movement from `setStartingPose`, so start poses,
  Cell positions, and pose-reset spots must all use this frame.
  `PoseLogging.toPose2dFromPedroInchesAsFtcCenterRotated` converts them to FTC center-origin meters for
  logging (`ftcX = 72 − pedroY`, `ftcY = pedroX − 72`, heading + 90°). That formula came over from DECODE and
  hasn't been checked against BIOBUZZ's official field coordinate system.
- Tuners are in `pedro/Tuning.java` (`@Tuner` procedures: mecanum, pinpoint, foresight, tests).

### Intake: `Ramp`, `Spinner`, `Transfer`

- **Spinner** (`spinner` motor, REVERSE, no encoder, brake): the intake roller. In = +0.98 and out = -0.98.
  It can also be set to a variable power.
- **Ramp** (two servos, left reversed, right = left + 0.024): down 0.475 and up 0.695 (user, 2026-11-21, from Ramp Test). The 0.475–0.7 clamp is on the left servo's position; the right follows at left + 0.024, so it reaches 0.719 at up. (Before 2026-11-21 the clamp lowered the left's max to 0.676 to keep the right under 0.7, so up never got past 0.676.)
  `init()` puts it **up**. A toggles it.
- **Transfer** (`transfer` motor, forward, no encoder, float; default power 1.0) moves Pollen to the
  shooter. **Blocker** servo: closed 0.495 and open 0.63 (clamped 0.49–0.65; closed changed 2026-12-01 by user). `init()` closes it.
  The blocker holds Pollen back from the flywheel.
- `Intake.intakeIn(pow)` / `intakeOut(pow)` run the spinner and transfer together.
- **Beam sensors and ball count** (`Spinner.java` and `utility/intakeUtility/RealTimeBallFilter.java` copied
  from the tip of `origin/feature/intakeSensors` on 2026-11-15, because the sensors weren't seeing balls; that
  branch's other changes were not brought over). `distance_1`..`distance_4`, where **`getState()` true means
  "broken"** (the older dev version inverted it with `!getState()`; not yet confirmed on the robot which is
  right). Sensor 1 is the entry and sensor 4 is the last one before the shooter.
  `Spinner.updateBallCount()` counts the sensors blocked **right now** every loop: a run of 2 blocked sensors
  next to each other counts as 1 ball (one ball straddling) while the spinner runs, other runs count 1 per
  sensor, and with the spinner stopped every blocked sensor counts as a ball. `RealTimeBallFilter` then takes
  the most common count over the last 7 readings (it only changes once a value shows up at least twice).
  `isFull()` is count ≥ 4. `setBallCount(n)` sets it, but the next update recomputes it from the sensors.
  The `sensor1Timer`/`sensor4Timer`/`sensor1HoldTimer` fields are unused leftovers.
  - **Bug (2026-11-17): in MainTeleOp the count reads 4 all the time.** Every sensor reading true gives 4
    whether the spinner runs or not (a run of 4 counts 4). Intake Sensor Test on the robot: still 4 when the
    sensors are blocked by hand, so the raw values never change (not an inversion; that would drop the count
    when blocked). **Cause found in git:** the teammate's commit `19eeb29` on `feature/intakeSensors` moved the
    sensors to **digital ports 0, 2, 4, 6** in `ivy_config.xml` *and* dropped the `!` from `getState()` in the
    same commit. On 2026-11-15 only `Spinner` was copied over, not the XML, so this branch still has ports
    1/3/5/7. Nothing is wired to those channels, an unconnected REV digital input reads true, and
    `deploySloth` pushes this XML to the hub, so all 4 read "blocked". **Fixed 2026-11-17:** the four ports
    in `ivy_config.xml` are now 0/2/4/6 (`Spinner` unchanged, `getState()` true = blocked). **Not yet
    rechecked on the robot** with Intake Sensor Test.
- **`IntakeControl` (rewritten 2026-11-15)** owns the ramp, spinner, transfer, and blocker. Every loop it
  picks one of these, in priority order:
  1. **LT (outtake):** spinner and transfer full power backward, blocker closed. It always works, even when
     full or in the middle of a shot.
  2. **Firing** (while `OuttakeControl.isFiring()` is true): blocker open, spinner and transfer in at
     `Intake.firePower` (Panels, default 0.75 set by the user 2026-11-29, was a fixed 1.0; `Intake` is
     `@Configurable` since 2026-11-29). At 1.0 a 4-ball
     dump takes ~200 ms (balls ~50–70 ms apart) while one ball's flywheel dip takes ~30–70 ms to recover, so
     the dips stack (150–200 RPM). The user is testing lower values to space the balls out.
  3. **RT (intake):** spinner full power. The transfer runs at 100% until sensor 4 trips (a ball is waiting
     at the blocker), then drops to 12% (20% once full). **At 4 balls the spinner drops to 30% too** (it doesn't stop; the
     user's call, 2026-11-15), so the balls are held without being pushed hard against the blocker.
  4. Otherwise stopped, blocker closed.

  The triggers are on/off (threshold 0.1), not proportional. The 3-argument constructor never fires
  (`IntakeDriveHoldTest` uses it).
- The older single-shot mode (gamepad 2 B/X) and the gamepad 1 Y blocker toggle were removed.
  [plan.md](plan.md) has an earlier transfer idea (idle at 30%) that the code doesn't do.

### Shooter (`Shooter`, `@Configurable`)

- **Two flywheel motors on one port** (confirmed by the user): they're wired together to Control Hub port 3,
  so in code it's one `flywheel` (REVERSE, `RUN_WITHOUT_ENCODER`, float). Both motors still drive the
  flywheel, so it has the same power as before the config change. Only one encoder can plug into the port.
  It's an ELC Encoder V2, 4000 ticks/rev (`TICKS_PER_REV`), 1:1 gearing, with `encoderSign` to flip direction.
  Both motors must spin the same way when given the same power (set by wiring/mounting, not code), and they
  share the port's current limit.
  `FlywheelEncoderDiagnostic` and `FlywheelVelocityTest` jog the flywheel at 0.15 power while RB is held.
- **RPM is measured from encoder position, not `getVelocity()`.** The hub reports velocity as 16-bit ticks/s
  (max 32767, about 490 RPM at 4000 ticks/rev), so `getVelocity()` overflows at shooting speed.
  `updateMeasuredRPM()` takes (change in position) / (time) over a window of at least `minSampleMs` (15 ms; was 25 until
  2026-11-29, shortened by the user once the read time came from the bulk read),
  and holds `currentRPM` between windows. The time comes from `utility/BulkReadClock`, because with MANUAL
  caching the position is from the loop's bulk read, not from when `Shooter` asks. `MainTeleOp` calls
  `BulkReadClock.update(allHubs)` at the top of each loop. **With PsiKit logging it doesn't touch the hubs:**
  PsiKit already sets its cycle timestamp, clears the caches, and bulk-reads every hub before `loop()`
  (`FtcLoggingSession.logOncePerLoop`, `FtcLogTuning.prefetchBulkDataEachLoop`), so `update()` just records
  `Logger.getTimestamp()`. `MainTeleOp` used to clear the cache again, which forced a second bulk read in
  user code and gave user code different values than the log. (Expected to save ~5.6 ms/loop, but the
  2026-11-29 logs showed no measurable drop in `UserCodeMS`; cause unknown. Verified it works: `Shooter/RPM`
  exactly matches RPM rebuilt from PsiKit's logged position and cycle timestamps.)
  Without PsiKit, `update()` clears and reads the hubs itself. OpModes that never call it leave the clock
  at 0 and Shooter times the `getCurrentPosition()` call itself (and restarts the window if the clock
  source changes). `Shooter`'s constructor resets the clock, since statics survive between OpModes. (An EMA on top of the
  window, `rpmSmoothing` 0.15, was tried in `ef73ed4` and removed in `2643259`: too much lag.)
- **Velocity control:** FTCLib `PIDFController` on RPM. The gains are `p=0.0025`, `i=0`, `d=0`,
  `f=0.000228` (user's tune, 2026-11-29), times battery compensation (12 V / lowest hub voltage). The voltage is cached and re-read
  every `voltageRefreshMs` (250 ms), and fresh on the first spin-up after `stop()`: `getVoltage()` is a
  separate hub command per hub, not part of the bulk read. Measured 2026-11-29: with the flywheel on and
  the robot not driving, `UserCodeMS` went from 17.4 to 11.6 ms after caching. Output is clamped to 0–1, so the
  flywheel never runs in reverse. **The PID only runs on loops with a new RPM sample**, and the power is
  held in between. Running it every loop made the D term spike: the error stayed flat for a few loops, then
  jumped. A target change takes effect at the next sample (up to one window late). A target of 0 or less
  resets the PID and sends 0 power.
- **Recovery boost** (**turned off by the user 2026-12-01**: `recoveryBoostEnabled` = false; `recoveryBandRPM` = 60, `recoveryBoostPower` = 0.8): when the
  RPM is more than the band below target, power is `recoveryBoostPower` (no battery compensation), or the
  PID output if that's higher (so spin-up from 0 still gets full power). The PID still runs so its state
  stays current. The boost was 1.0 at first; in the 2026-11-29 13:16 rlog it overshot +75 to +92 RPM after
  6 of 9 four-ball dumps (peak ~180–280 ms after the first ball left the sensors), which the user saw as
  the 4th ball sometimes going too far, so the user capped it at 0.85; on 2026-12-01 it went to 0.75 and then 0.8. The boost never lowers power below the PID: at ~2090 RPM the PID itself asks for more than 0.8 once the dip is past ~130 RPM. Why: the 2026-11-29 logs showed real shooting dips of ~150–190 RPM (4-ball dumps
  ~200–300 ms to get back within 40 RPM; one ball 30–70 ms). With `p=0.0025` the PID only reaches full
  power ~200 RPM below target and pushes weakly near the target, so the end of the recovery was slow.
  The boost also applies on spin-up and when the target jumps up (it was full power there anyway past
  ~200 RPM of error). Possible next steps not done: a power kick when feeding starts, retuning P.
- **Near-target cap** (`nearTargetCapEnabled`, `nearTargetBandRPM` = 150, `nearTargetMaxPower` = 0.8; user,
  2026-12-01, band was 200 at first): when the RPM is within 150 of the target (above or below), power can't
  go above 0.8. It's applied last, so it limits the PID (and the boost, if that's turned back on). With
  the boost off, at ~2090 RPM the PID only asks for more than 0.8 on dips of ~130–150 RPM and the last
  ~130–150 RPM of spin-up, so the cap only trims those; past 150 RPM the PID applies uncapped (~0.95 at 190).
  Unit test: `flywheelPowerIsCappedNearTarget` (turns the boost on at 1.0 so the cap is what limits).
- `Shooter` logs `Shooter/RPM`, `Shooter/Power`, `Shooter/RecoveryBoost`, `Shooter/NearTargetCap` to PsiKit every loop.
  (`OuttakeControl`'s `Shooter Current RPM` is only logged with telemetry, ~4/s.) PsiKit also logs
  `HardwareMap/flywheel/currentPos` every loop, so full-rate RPM can be rebuilt from the encoder offline.
- **Steady-state noise is small** (2026-11-29 logs): ~30 RPM sample to sample, plus a few single-sample
  spikes per minute. Most big swings in the logged RPM are the target changing with distance (tables).
  A median-of-3 filter was suggested for the spikes but isn't done.
- **Loop timing logs:** `MainTeleOp`, `Robot`, `Intake`, `Outtake`, and `Vision` wrap each part of the loop in
  PsiKit `Logger.timeMs(...)` (no-op without PsiKit), logged under `LoopTimes (ms)/...`: `DriveControl`,
  `DriveUpdate`, `Control/<class>`, `RobotUpdate`, `Telemetry`, `Robot/UpdateShooting`,
  `Robot/IntakeCommands`, `Robot/<subsystem>`, `Intake/Ramp|Spinner|Transfer`, `Outtake/Shooter|Turret|Lights`,
  `Vision/Limelight|HuskyLens`. Added 2026-11-29 because `UserCodeMS` was ~10 ms idle and ~18.5 ms while
  driving with the flywheel on, and PsiKit only times user code as one block. The telemetry part of
  `loop()` moved into `updateTelemetry()` so it could be timed.
- **`distance_1` read blocked (`getState()` true) for the whole of every MainTeleOp log on 2026-11-29**, while
  sensors 2–4 changed normally. The user is checking the hardware. Anything counting balls with it sees one
  too many.
- `isAtRPM(tolerance)`: the flywheel is on and within `tolerance` RPM of its target. `update()` reads the
  speed even while the flywheel is off, so this can't pass on an old reading.
- `shootRPM` (default 2000, step 100, max 6000) is the "shooting" speed. `toggleShooting()` switches the
  target between 0 and `shootRPM`. Changing `shootRPM` while shooting applies right away.
- **Hood** servo: 0.39–0.82, step 0.02, nominal start 0.5. The hood isn't written at init.
  TODO in the code: check that a higher position raises the hood.
- **Shot tables: `utility/shooterUtility/ShooterData`** (FTCLib `InterpLUT`, distance in inches → RPM and →
  hood position, via `getRPMVal`/`getAngleVal`). Copied in layout from the 2025 `ShooterData` (repo
  `Terabridges/2025_Decode`, branch `VF3LIX`, minus the shot-time table). **Ten measured rows** (2026-11-17,
  odometry distance, red close Cell). It replaced the 2026-11-10 six-row table (17.9–55.2 in.), which is in git
  history. 12.8–48.5 came from `shotData_20261117_185320.csv` (robot straight back from the close Cell, around
  x 57–61); 54.6–87.5 came from `shotData_20261117_191338.csv` (from the left and right corners). Each row's
  pose is a comment in the code.

  **`ShooterData.java` is the only source of truth for the values: the user tunes rows by hand** (user,
  2026-11-21). So this doc doesn't copy them; read the file. Since the measurement, hand edits have smoothed the
  RPM and hood rows (for example 48.5 in. went from 2270 / 0.810 as measured to 2230 / 0.760, removing a dip where
  the two runs met).

  **In use since 2026-12-01 (user): the teammate's 2026-11-27 retune as measured** (commit `b7def4a`, no +20
  RPM, no blending), seven rows at 22.6–87.5 in. (2030 / 0.490 at 22.6 in. up to 2520 / 0.820; end rows
  2070 / 0.400 and 2520 / 0.820). The user had replaced it on 2026-11-29: first with +20 RPM on every row
  (`7dd230a`), then with a blended, smoothed ten-row table (`df74f60`: the average of the older table, git
  `4f81b23`, and the retune +20, rising 2070 / 0.400 to 2530 / 0.820 over 12.8–87.5 in.; not measured
  directly). The user went back to the unedited retune on 2026-12-01, then hand-lowered two RPM rows the
  same day (22.6 in. 2030 → 2010, 30.0 in. 2070 → 2010, 37.3 in. 2080 → 2065; marked in the code). The flight-time table kept its
  2026-11-29 smoothing.
  About the retune: the ten-row description above is the older table (in git before `b7def4a`). Compared with
  the older table the retune asks ~40–110 RPM less from 22–65 in. (most around 42 in.), hood within ±0.04, same at
  87.5 in. It has no rows under 22.6 in., but the 0 in. end row still holds the older
  table's nearest row for the hood (0.400). The RPM end row (`MIN_RPM`) was 2070 from the old table too, which made RPM rise going closer than 22.6 in.; on 2026-12-01 the user set it to 1990 (20 below the 22.6 in. row), so RPM now eases down under 22.6 in. Caveats: it was collected with the `TurretAim` target shift on (now off by default) and the
  older table with the old 28-tick `getVelocity()` RPM, so the two aren't directly comparable. A fresh table
  with the current setup (shift off, final `firePower`) was suggested.

  **Graphs:** `python TeamCode/doc/tools/plot_shooter_data.py` (from the repo root) redraws
  [shooter-rpm.png](images/shooter-rpm.png), [shooter-hood.png](images/shooter-hood.png), and
  [shooter-shot-time.png](images/shooter-shot-time.png) from the current files. It parses the rows out of
  `ShooterData.java` (dots), compiles that file and runs FTCLib's real `InterpLUT` for the line, and reads
  `hoodMin`/`hoodMax` from `Shooter.java`. It also notes any row that goes down. Needs matplotlib, a JDK, and FTCLib
  in the Gradle cache (any build). Rerun it after editing the tables. `InterpLUT` is not perfectly monotone: e.g.
  hood wiggles about 0.001 between 54.6 and 66.3 in., under `OuttakeControl`'s 0.002 hood deadband.
  Older one-off plots: [shot-table-2026-11-17.png](images/shot-table-2026-11-17.png) (the as-measured table) and
  [shot-positions-2026-11-17.png](images/shot-positions-2026-11-17.png) (where each row was saved on the field).
  End rows at 0 and 1000 in. **repeat the nearest measured row** (2070/0.400 and 2520/0.820), so outside
  12.8–87.5 in. the tables hold flat instead of bending toward made-up values. Hood 0.820 is `Shooter`'s
  `hoodMax`, so from about 68 in. on the hood is at its limit and only RPM rises. `InterpLUT.get()` throws at or
  past the end rows, so the getters return `INVALID` (-2) outside 0 < d < 1000. `OuttakeControl` (MainTeleOp) and Test Shot read it. Fill it with the **Shot Data Collector** OpMode:
  distance from `TurretAim` (odometry) or a Panels `manualDistance` override; RB fires one ball (open blocker +
  spinner and transfer at `feedPower` 1.0 for `feedTimeMs`, only when RPM is within `readyTolerance`); RT loads
  with the spinner on the trigger but the **transfer at `loadTransferPower` 0.45** (user, 2026-11-17); Y saves, **gamepad 2 LB** deletes the last row; X
  switches the turret between locked forward and tracking; **B switches alliance during the run** (init: X blue,
  B red). Because B is taken, this OpMode overrides `DriveControl.updateButtons()` so only Back (field-centric)
  works: **no slow mode here**. CSV columns: `distance_in, rpm, hood, x, y, heading_deg, alliance,
  distance_source`, where x/y/heading are the robot's odometry pose (team frame, inches/degrees) at the moment Y
  was pressed. The telemetry paste lines also show that pose in a trailing `//` comment. No beam sensors on this
  branch, so a shot is timed.
  Unless autonomous handed off a pose, it sets the pose at Start to **(7.58, 8.19) heading 90°**: robot in
  the audience-left corner, back to the audience wall, facing away from the audience (half the width in x,
  half the length in y). `startX/startY/startHeadingDeg` are Panels values.

### Turret (`Turret`)

- **Two paired continuous-position servos**, `turret_left` and `turret_right`, on the **same gear**.
  Right command = left + `rightTurretOffset` (-0.008). The PWM range is extended to **500–2500 µs**, with
  positions 0–1 clamped so both commands stay in range.
- **Gearing:** servo 0–1 is one full servo turn (360°), which is **480° of turret** through 3:4 gears.
- **Wrap danger:** the servo takes the shortest way to a new position. If the command gets 0.5 or more
  ahead of the real servo, it spins the wrong way across 0/1. So **every move is rate-limited**: `update()`
  steps `turretCurrentPos` toward the target at `turretVel` servo units/s (default 0.8, raised from 0.5 to 0.65 then 0.8 on 2026-12-01; manual 0.3).
  `init()` is the one direct write, to 0.5, because the real position at startup is unknown.
- API: `moveTurret(pos[, vel])`, `setTurretVel(vel)` (where 0 stops), `turnTurretLeft/Right()`,
  `stopTurret()`, `aimAt(angleRad)`, `getTurretPos()`, `getTurretTargetPos()`, `isTurretAtTarget()`,
  `isTurretNearTarget(tolDeg)` (commanded position within `tolDeg` turret degrees of the target; it doesn't
  use the analog encoder).
- **`aimAt(angleRad)`** (call every loop while tracking): angle from the robot's front, counterclockwise
  positive. 0.5 points straight back, so `positionFor` first measures the angle from straight back
  (`wrap(angle − 180°)`), then servo position = `0.5 + turretDirection · thatDeg / 480`. Forward (0°) is
  0.125 or 0.875. Within about 60° of straight forward there are two positions a full
  turn (0.75) apart that point the same way; `positionFor(angle, fromPos)` takes the in-range one closer to
  the current position, so the turret only swings around when it hits the end of its range. The move still
  goes through `moveTurret`, so it stays rate-limited. `turretDirection` (+1) is **confirmed** (user,
  2026-11-15: tracking points the right way).
- `turret_left_analog` is read through `AbsoluteAnalogEncoder` (0–3.3 V → 0–360°), but **Turret doesn't use
  it in control yet**.
- **At servo position 0.5 the turret points straight back** (the user corrected an earlier note that said
  forward). `init()` moves it there. In code: `turretStartAngleDeg = 180`.
- **Range: the full 0–1 servo range is used on purpose** (confirmed by the user). That's about 480° of
  turret, so it covers more than a full circle. For some headings there are two servo positions that point
  the same way; aiming code should pick the one closer to the current position.
- **Turret logging (added 2026-12-01, to check 0.8):** `Turret.logPsiKitData()` logs `Turret/TargetPos`,
  `Turret/CommandPos` (servo units), `Turret/CommandLagDeg` ((target − command) × 480, what
  `isTurretNearTarget` checks), `Turret/EncoderVolts` and `Turret/EncoderServoDeg` (left servo shaft, 0–360 per
  servo turn; offset and direction not calibrated, so compare motion, not value). `Outtake.logPsiKitData()`
  logs `Outtake/AutoFiring`, `Outtake/ManualFiring`, `Outtake/TurretNearTarget`, then the turret. MainTeleOp
  calls `robot.outtake.logPsiKitData()` every loop after `robot.update()` (timed as `LoopTimes (ms)/OuttakeLog`).
  The analog read comes from the bulk read. This is the first time the turret encoder is read in a match OpMode.
  **In the 2026-12-01 rlogs `turret_left_analog` read a flat 0.000–0.001 V the whole time** (turret swinging,
  so it isn't connected where the config says: Expansion Hub analog 0). The user thinks the feedback wire may be
  on the right servo only; either servo works since both turn the same gear. Both turret servos plug into the
  Control Hub, so the wire may be on the Control Hub's analog port. Use Turret Encoder Finder to find it, then fix
  `ivy_config.xml`.
- TODO in the code: measure the real top speed (the user will). Until then `turretDefaultVel` 0.8 is a guess. Above the servos' real top speed, the commanded position runs ahead of the real turret and auto shoot (which checks the commanded position) could fire early.
- **`utility/shooterUtility/TurretAim`** (pure math, no hardware): `update(pose)` once per
  loop, then `getTurretAngle()` (radians from the robot's front, counterclockwise positive, (-π, π]),
  `getDistance()` (turret pivot → Cell, inches, the `ShooterData` input), and `getCell()`. It picks the close
  or far Cell from the robot's y with a hysteresis band (`cellSwitchY` 72, `cellSwitchBand` 6), mirrors red
  Cell positions for blue (`144 − x`), and adds the turret pivot offset rotated by heading. The robot spins
  about its center (the Pedro pose). **Robot: 416 mm long × 385 mm wide** (16.4 × 15.2 in.). The turret
  center is 189 mm from the back, so **19 mm (0.748 in.) behind the robot's center, centered side to side**
  (`turretOffsetForward = −19/25.4`, `turretOffsetLeft = 0`). **Red Cells: close (59.25, 56.2), far (59.25, 87.8)** (the user's current values,
  2026-11-15; they're still collecting data. The older (56.8, 50.7) / (56.8, 93.3) are commented out in the
  code). All are `@Configurable`. `OuttakeControl` calls `update(pose, velocity)` and `turret.aimAt(...)` every
  loop.
- **Target shift (teammate, `b7def4a`, 2026-11-27), OFF by default since 2026-11-29** (`targetShiftEnabled`,
  user wanted to test without it). When on, before the lead it moves the Cell's x by
  `shiftDepthFactor` (7.5) × (Cell x − turret x) / |Cell y − turret y|, clamped to ±`maxTargetShift` (7 in.):
  about 7.5 × tan(angle off straight-on), toward the side of the Cell away from the robot (aim at the part
  of the opening still visible from an angle). Caveats: it overwrites `targetX`, so `getTargetX()` and the
  table distance (`realDistance`/`distance`) use the shifted point, not the real Cell; the 11-27 tables were
  collected with it on and the 11-17 tables (in use) without. It depends on position only, not robot
  heading. `TurretAimTest` turns it on for its shift tests and back off in `@After`.
- **Unit tests (2026-11-29):** 3 `MechanismLifecycleTest` shooting tests fail, also on `b7def4a`: their fake
  flywheel reports speed through `getVelocity()`, but `Shooter` measures it from encoder position now.
  `MechanismLifecycleTest` sets `Shooter.minSampleMs` and `voltageRefreshMs` to 0 (restored in `@After`)
  because it calls `update()` microseconds apart.
- **Shooting on the move (lead, added 2026-11-19)** in `TurretAim`. `update(pose, velocity)` (or
  `update(x, y, heading, vx, vy)`) aims at a **virtual target = Cell − robot velocity × flight time**. It repeats
  `leadIterations` (5) times because the flight time comes from `ShooterData.getShotTimeVal(distance)`, which
  depends on the aim distance. `getTurretAngle()` and `getDistance()` then use that aim point, so the turret
  **and** the RPM/hood tables are led. `getRealDistance()` is to the real Cell. The old `update(pose)` /
  `update(x, y, heading)` don't lead (velocity 0), so the Shot Data Collector and Test Shot are unchanged.
  Panels: `leadEnabled` (true), `leadScale` (1.0, multiplies the flight time; raise it if shots land behind the
  direction of travel), `leadMinSpeed` (2 in/s, slower counts as stopped). It uses the robot center's velocity
  (field frame, confirmed on the robot) and ignores turning (the pivot is only 0.75 in. off center), delay, and
  the turret's slew time. `TurretAim` builds its own `ShooterData` for the flight-time table. Getters:
  `isLeading()`, `getFlightTime()`, `getLeadOffset()`, `getAimX/Y()`. Unit tests in `TurretAimTest`.
- **Shot-time table** (`ShooterData.getShotTimeVal`). **In use since 2026-11-29 (user): a smoothed 8-row
  version** of the measured table, same ends but the climb spread out so it always rises (checked through
  `InterpLUT`; steepest slope 0.0083 s/in. vs 0.0186 before):

  | Distance (in.) | 18 | 26.9 | 35.7 | 44.6 | 53.4 | 62.3 | 71.1 | 80 |
  |---|---|---|---|---|---|---|---|---|
  | Flight time (s) | 0.50 | 0.55 | 0.61 | 0.68 | 0.73 | 0.78 | 0.82 | 0.85 |

  The measured table it came from (by the user 2026-11-19 from slow-motion video, ball leaving the flywheel to
  reaching the Cell opening, shooting with the 11-17 RPM/hood tables; unchanged in git from `0278a42` until
  2026-11-29; Matt's earlier table in `151fc90` on `feature/Shooting` is different and was never used):

  | Distance (in.) | 18 | 27 | 38 | 50 | 66 | 80 |
  |---|---|---|---|---|---|---|
  | Flight time (s) | 0.50 | 0.50 | 0.65 | 0.70 | 0.80 | 0.85 |

  Both were made with the older 11-17 RPM/hood tables, not the teammate's 11-27 retune now in use, so flight times may have shifted.
  End rows at 0 and 1000 in. repeat 0.50 and 0.85; outside 0 < d < 1000 it returns `INVALID` and the lead is
  skipped. These are long, lobbed shots, so the lead is big: at 40 in/s the aim point moves about 26 in.
  Plot: [shooter-shot-time.png](images/shooter-shot-time.png) (see "Graphs" under Shooter; the one-off
  [shot-time-2026-11-19.png](images/shot-time-2026-11-19.png) is the measured data). In the measured table the
  steepest part was 27 → 38 in. (0.50 → 0.65 s), which the smoothing removed. The file may be hand-edited later.
- **Shooting zone** (`TurretAim.isInZone()`, from the user; **shrunk 2026-11-29**): the first row of tiles plus a
  third of the second row behind the Cell being aimed at, and tile columns 2–4 counted from the left wall. In
  the team frame, for the red close Cell that's **24 ≤ x ≤ 96 and y ≤ 32** (`zoneSideMin`, `zoneSideMax`,
  `zoneDepth`). The far Cell's zone is the same thing from the far wall (y ≥ 112). It checks the robot's
  center. Blue's is red mirrored across x = 72 (48 ≤ x ≤ 120). (2026-11-15 to 11-29 it was rows 1–2, columns
  1–5: x ≤ 120, y ≤ 48.) **Only TeleOp auto shoot uses it**: `Outtake.setZoneRequired(false)` is called by
  `BaseAutoOpMode` (user: autonomous shouldn't need the zone), so `ShootAction` fires wherever the routine
  stops. The current auto shooting spots happen to be inside it anyway (red preload ~(31.6, 9.2), Two Tip
  garden shot (48, 119), flower shot (48, 127.9)).
- Assembly and calibration: [turret-servo-assembly-aligner.md](turret-servo-assembly-aligner.md). That
  OpMode uses the older device names `turretL`, `turretR`, `floodgate`, and `turretAnalog`. Check those
  against the XML before running it.

### Lights

- `light_left` and `light_right` are goBILDA RGB indicator lights on servo ports: the servo position picks the
  color (`setLights(pos)` sets both). **Ball-count lights (user, 2026-11-21):** `OuttakeControl.updateLights()`
  sets them every loop from `spinner.getBallCount()`: **0 = off, 1–3 = orange, 4 = green** (`lightColorFor`,
  unit-tested in `OuttakeLightsTest`). Telemetry line `Lights`. So they're only as right as the ball count (see
  the beam-sensor notes in Intake).
- Colors are `@Configurable` in `Lights`: `OFF` 0.0, `ORANGE` 0.333, `GREEN` 0.500. goBILDA's chart runs in
  rainbow order: 0.277 red, 0.333 orange, 0.388 yellow, 0.444 sage, 0.500 green, 0.555 azure, 0.611 blue,
  0.722 violet, 1.0 white. It started as last year's yellow 0.388 / green 0.475 (2025 `Lights.java`, `VF3LIX`),
  but on the robot **yellow looked too much like green** (user, 2026-11-21), so 1–3 became orange and green moved
  to true green, twice as far apart. Orange vs green is hard for red-green colorblind drivers; blue or white
  would be the swap for 1–3 if that matters. `Lights` only writes a light when its color changes, and `init()`
  turns them off.
- Mike's branch `origin/feature/migrateVisionToIVY` (`57fb2ba`, "lights", not merged) has its own
  `Lights.setLightsAuto(intake, outtake)`: red on a shooter fault, blue at 4 balls and at speed, plus a
  `Shooter.hasFaultOrTimeout`. Merging it will conflict with this in `Lights` and `OuttakeControl`.

### Vision (`Vision`, singleton)

- **Limelight 3A**, pipeline 0. `hasTarget()`, `getTx()/getTy()` (uncropped, `NC`), `getArea()`,
  `getCurrentTagId()`, and detector results.
- **Pollen location:** each detector result's pixel center goes through a **homography** to a robot-relative
  offset (inches), which is then rotated by heading and added to the robot pose. `Cluster` groups balls
  within 0.5 units and scores each cluster by the sum of its confidences. `getBestClusterPose(robotPose,
  offsetInches)` returns an approach pose facing the best cluster.
  - This is in `DetectedBall(LLResultTypes.DetectorResult, Pose)` (from `dev`). Before the merge,
    `feature/Shooting` had the math in `Vision` (camera height 6.97 in., pitch 20°, forward offset 4.72 in.,
    Pollen height 2.86 in., 50 ms look-ahead velocity prediction).
  - Open TODO: driving straight to Pollen may be blocked, and starting a new path over a running one could
    be dangerous.
- **HuskyLens** (optional) runs `TAG_RECOGNITION`. **It uses learned IDs 1–16, not the printed AprilTag
  numbers.** The mapping is in [huskylens-tags.md](huskylens-tags.md); for example, learned ID 1 is tag 42.
  Its purpose is to **detect which side of the hive is open**.
- `VisionSnapshotCollector` (a test OpMode) captures images for training the Limelight model.

## 9. Driver controls (`MainTeleOp`, from code)

[gamepadControls.md](gamepadControls.md) is the team's control sheet. Keep it and this section matching the
code, and ask before assigning the empty buttons.

**Gamepad 1**

| Input | Action | Class |
| --- | --- | --- |
| Left stick | Drive (forward/strafe), robot-centric | `DriveControl` |
| Right stick X | Turn | `DriveControl` |
| LB (held) | Slow mode (×0.5): on when pressed, off when released | `DriveControl` |
| RT | Intake in (see `IntakeControl` in section 8) | `IntakeControl` |
| LT | Outtake: spinner and transfer full power backward | `IntakeControl` |
| A | Toggle ramp | `IntakeControl` |
| B | Toggle flywheel. Turning it off also turns auto shoot off and stops a manual shot | `OuttakeControl` |
| X | Toggle auto shoot. Turning it on also turns the flywheel on | `OuttakeControl` |
| Y (hold) | Manual shot: flywheel on, fires while held once at speed, stops when let go | `OuttakeControl` |
| D-pad down | Switch the target Cell (close ↔ far, starts on close). Only gates auto shoot | `OuttakeControl` |

**Gamepad 2**

| Input | Action | Class |
| --- | --- | --- |
| Start | Switch alliance red ↔ blue, in INIT or during the match | `MainTeleOp` |
| X | Reset the pose: **close corner** (alliance side wall, back to the audience wall, facing +y, 90°), and clear the shot offsets | `MainTeleOp` |
| A | Reset the pose: **far corner** (alliance side wall, back to the rear wall, facing −y, −90°), and clear the shot offsets | `MainTeleOp` |
| Y | Recalibrate the Pinpoint gyro (`DriveManager.recalibrateImu()` → `recalibrateIMU()`); drive held at zero for `imuCalibrateSec` 0.5 s | `MainTeleOp` |
| D-pad up / down | Hood offset + / - 0.01 | `OuttakeControl` |
| D-pad left / right | Turret offset + / - 1° (left = counterclockwise) | `OuttakeControl` |
| RB / LB | RPM offset + / - 25 | `OuttakeControl` |
| B | Clear all three offsets | `OuttakeControl` |

**Alliance (user, 2026-11-21):** gamepad 2 Start switches it, in INIT (shown at the top of init telemetry) or
during the match (top of running telemetry). MainTeleOp keeps it in a `private static`, so it's **remembered
between runs until the Robot Controller app restarts**; it starts red. It goes to `OuttakeControl.setAlliance`
(→ `TurretAim`: which hive, which zone), the reset corners, and the no-auto start corner (with the close/far
pick, since 2026-12-02). It isn't taken from autonomous yet.

**Reset corners (user, 2026-11-21)** come from `FieldPoses.allianceCorner(alliance, far)`, robot center from
`RobotGeometry`, plus the `RobotGeometry.wall` gap (1 in.) moved away from each wall (added 2026-11-21):
red = left wall x 8.58, blue = right wall x 135.42; close y 9.19, far y 134.81. Red close is
`AUDIENCE_LEFT_CORNER_START` + the gap, the same as MainTeleOp's start pose. Pedro stores −90° as 270°.
**Wall gap rule:** every pose against a wall is moved *away* from it by `wall` (+ from the audience/left
walls, − from the rear/right walls). `RED_REAR_START` had `+ wall` (1 in. into the rear wall, so
`BLUE_AUDIENCE_START` was 1 in. into the audience wall); fixed to `- wall` on 2026-11-21.

**Gyro recalibrate (user, 2026-11-21):** gamepad 2 Y calls the Pinpoint's `recalibrateIMU()` (new gyro zero,
~0.25 s, robot must be still; keeps x, y and heading). It slows future drift but doesn't fix heading error
already built up, so in the corner press it **with X or A**; when there's no time to sit still, press X/A alone.
The physical Pinpoint button is `resetPosAndIMU()` (also zeroes the pose). Pedro's `PinpointLocalizer` already
runs `recalibrateIMU()` + a 500 ms sleep when it's built (default `ResetMode.RECALIBRATE_IMU`). X and A also
call `OuttakeControl.clearOffsets()` (same as B).

### How shooting works (`OuttakeControl`, `@Configurable`)

- **The turret tracks the Cell all the time**, from Start, using `TurretAim` and the odometry pose.
- **While the flywheel is on**, its RPM and the hood come from `ShooterData` for the current distance, plus the
  gamepad 2 offsets. The hood is only rewritten when the wanted value moves more than 0.002.
- **Target Cell (gamepad 1 D-pad down, added 2026-11-15):** the robot can't tell which Cell the hive has tipped
  open, so the driver picks it: `targetCell` toggles CLOSE ↔ FAR, starting on CLOSE (the y < 72 one). It
  doesn't change aiming (the turret still aims at the Cell on the robot's own half, `TurretAim.getCell()`);
  it only stops auto shoot unless `turretAim.getCell() == targetCell`. Telemetry shows "Target Cell".
- **Auto shoot (X)** starts firing when all of these are true: the ball count is at least 1, the Cell on the
  robot's half is the target Cell, the robot is in the zone (`TurretAim.isInZone()`; TeleOp only), the flywheel is within `rpmTolerance` (50) of its target, and the turret
  is within `turretToleranceDeg` (3°) of its aim. **Once it starts it dumps every ball**: it keeps firing
  until the count reaches 0, the robot leaves the zone, the target Cell is switched away, or auto shoot is
  turned off. RPM and turret aren't
  checked again mid-dump, because the RPM dips after every ball.
- **Manual shot (hold Y)** (changed 2026-11-21 from a timed macro; `shootMacroMs` is gone) ignores the ball
  count, the zone, and the turret. Pressing Y turns the flywheel on; while Y is held it starts firing as soon as
  the flywheel is within `rpmTolerance`, and keeps firing (RPM not rechecked) until Y is let go or the flywheel
  is turned off. The flywheel stays on afterward. Done with an `EdgeDetector` that has both a press and a
  release action (`connect(supplier, onPress, onRelease)`).
- "Firing" only sets `isFiring()`. `IntakeControl` opens the blocker and runs the feed while it's true, so
  `OuttakeControl` must update before `IntakeControl` (MainTeleOp's control order).
- The alliance starts red (`new TurretAim(Alliance.RED)`); `setAlliance()` changes it (MainTeleOp: gamepad 2
  Start).
- Telemetry shows what auto shoot is waiting on (no balls, wrong half for the target Cell, not in zone,
  flywheel speed, or turret).

**Auto Select menu (before Start):** D-pad up/down browses, A enters or confirms, B goes back.

## 10. Autonomous framework

- **Entry points:** "Auto Select" (competition) and "Auto Path Test". Both use the same `AutoCatalog`.
  Path Test runs the paths but skips mechanism actions, and never builds `Robot`.
- **Selection** goes alliance → side (Garden/Loading) → routine. `AutoConfig` holds the name, alliance,
  side, and **measured start pose**. Alliance isn't mirrored automatically: every entry needs its own
  correct pose.
- **`AutoRoutine`:** `start/update/stop`, `result()` (READY/RUNNING/SUCCEEDED/TIMED_OUT/CANCELLED), and
  `state()`. It's nonblocking. **Routines must not call `follower.update()` or `robot.update()`**, because
  `BaseAutoOpMode` does that.
- Mechanism behavior goes through `context.mechanismAction(robot -> new SomeAction(...))`, so Path Test can
  replace it with an action that finishes immediately. Register routines that use mechanisms with
  `requiresRobot = true`.
- **Current state:** only `DoNothingRoutine` is registered (for all 4 alliance/side combinations).
  `FieldPoses` has only `TEST_START = Pose.zero()`. No field poses have been measured yet.
- To add an auto: measure the start pose and add it to `FieldPoses`, add a paths class (group related
  paths), add a routine with its own state machine and timeouts, then register it in `AutoCatalog.ENTRIES`.

## 11. Test and calibration OpModes (`opmodes/tests`)

| Driver Station name | Purpose |
| --- | --- |
| ShooterTunerPIDF | Tune flywheel PIDF live with Panels |
| Flywheel Raw Encoder Test / Flywheel Encoder Diagnostic | Check flywheel encoder and velocity |
| TurretServoAssemblyAligner / TurretServoVerifier | Mesh the paired turret servos and find `rightOffset` |
| Turret Encoder Finder | Find which analog port the turret servo's feedback wire is on: reads all 4 analog ports on every hub from the bulk read (config not needed), shows now/min/max and flags a port that swings > 0.3 V. A sweeps the turret (`sweepMin`/`sweepMax` 0.35–0.65), left stick X moves it by hand, B goes to 0.5, Y resets min/max |
| ServoLimitFinder / SETSERVO | Find servo limits and set default positions |
| Vision Snapshot Collector | Collect Limelight training images |
| Shot Data Collector | Fill `ShooterData`: tune RPM/hood per distance, fire single shots, save rows (telemetry paste lines + `/sdcard/FIRST/shotData/shotData_<time>.csv`) |
| Test Shot | Test `ShooterData`: same as the Shot Data Collector (drive, alliance on B, turret toggle on X, RB fires one ball when READY), but RPM and hood come from the tables for the current distance every loop, and nothing is saved. RT intaking runs the transfer at `loadTransferPower` 0.45, the same as the collector. Hood is only rewritten when the table value moves more than 0.002. Out-of-range distance (INVALID) holds the flywheel off |
| Intake Sensor Test | Debug the beam sensors and ball count. Per sensor: raw `getState()`, what `Spinner` calls it (BLOCKED/clear), how many times the raw value changed, and the port (`getConnectionInfo()`). Also the raw per-loop count (a copy of `updateBallCount()`'s rules, since Spinner keeps it private), Spinner's filtered count, the same filter run on the copy (should agree), `isFull()`, and the spinner state and which count rule applies. RT/LT run spinner + transfer in/out with power from the trigger, A resets the change counters. Blocker closed, flywheel off. Sensor lines also show during Init |
| Blocker Test | Find the blocker positions. Gamepad 1 A toggles blocking / open. `blockingPos` (0.505) and `openPos` (0.63) are Panels values and move the servo live. Writes the `blocker` servo directly (not through `Transfer`), clamped only to 0–1, and warns when a value is outside Transfer's 0.5–0.65 clamp. Nothing moves at Init; Start goes to blocking. Copy final values into `Transfer` |
| Ramp Test | Find the ramp positions. Gamepad 1 A toggles up / down. `upPos` (0.695), `downPos` (0.475), and `rightOffset` (0.024) are Panels values and move the servos live. Sets up `ramp_left` (reversed) and `ramp_right` (= left + offset) like `Ramp` but writes them directly, clamped only to 0–1, and warns when a position is outside Ramp's clamp. Nothing moves at Init; Start goes up. Copy final values into `Ramp` |
| MainTestTeleOp | Near-empty scratch TeleOp |
| IntakeDriveHoldTest | Intake with drive-or-hold (was `IntakePlusPredictiveTrackingTeleop`) |
| Drive Comparison Test | Compare DIRECT and PEDRO drive, toggle rates |
| Auto Path Test | Run auto paths without mechanisms |

## 12. Logging and telemetry

- TeleOp sends telemetry to both Panels and the Driver Station through `JoinedTelemetry`, at about 5 Hz
  (every 200 ms) to keep loops fast.
- **Exception: the Shot Data Collector** writes its telemetry to Panels every loop (and to the Driver Station
  every 200 ms), so the numeric `Target RPM` / `Current RPM` lines graph smoothly in Panels (user, 2026-11-17).
  Panels throttles its own sends to `telemetryUpdateInterval` (75 ms default), and each send replaces all its
  lines, so the full set has to be written every loop, not just the RPM.
- PsiKit `Logger.recordOutput` keys include the shooter's target and current RPM, vision tx/ty/area, and
  `PoseLogging`'s `Pinpoint/*` and `Localization/*`.
- `MainTeleOp`'s running telemetry is trimmed (user, 2026-11-15, "for now") to the pose, `OuttakeControl`, and
  `IntakeControl` only. Vision, drive/`DriveControl`, and the loop/drive/mechanism timing (ms) were removed;
  the timing code is in git history if it's wanted back. Init telemetry is unchanged.
  **Added 2026-11-19 (shoot on the move, step 1):** `Velocity x / y`, `Speed` (in/s), and `Travel dir / heading`
  from `follower.velocity()`, to check the velocity is field-frame and see how noisy it is at rest. Also from
  `OuttakeControl`: `Distance (in)` (turret pivot to the real Cell) and `Lead` (flight time, how far the aim
  point moved, and the table distance; or "stopped" / "off (Panels)"). The `Aim` line's distance is the real one.

## 13. Merge of `dev` into `feature/Shooting` (2026-11-10)

`origin/dev` (`53538c1`) was merged into `feature/Shooting` as `0251b8c`. The user asked to **keep this
branch's shooter behavior**, so where the two differed:

- **Shooter:** kept this branch's **`RUN_WITHOUT_ENCODER`** (the PIDF controls speed, so the hub's own
  velocity loop shouldn't run on top). `dev` had `RUN_USING_ENCODER`. **PIDF is `dev`'s newer one:
  p 0.0014, i 0.00008, d 0, f 0.000213** (tuned Oct 25 with both motors on one port; the user chose it after the merge,
  replacing this branch's f 0.00023). **Direction is FORWARD** (the user's call after the merge, same as
  `dev`). Kept `dev`'s `getFlywheelVel()` because `OuttakeControl` logs it.
- **MechanismLifecycleTest:** kept this branch's flywheel-failure test (renamed for the single `flywheel` name); `dev` had
  deleted it.
- **Drive.java:** took `dev`'s (this branch only removed a blank line).
- **ivy_config.xml:** `dev`'s single `flywheel`. The Pinpoint is physically on **I2C port 1** (confirmed by the
  user). PR #12 (`156f204`, Oct 29) tried to move it there with `port="1" bus="0"`, but **in the FTC config XML
  `bus` is the physical I2C port and `port` is only the device's slot on that bus** (checked in RobotCore 12.0.0
  `LynxI2cDeviceConfiguration`: `bus` defaults to `port` only when missing). So that line still meant I2C 0, and
  the robot showed "error communicating with pinpoint". Fixed to `port="0" bus="1"` on 2026-11-10.
  `deploySloth` pushes this XML to the Control Hub, so a wrong bus means Pedro can't reach the Pinpoint.
  `summerbot_config.xml` has the same `port="1" bus="0"` line (not changed; different robot).
- **Shot Data Collector** was updated for `dev`'s new `Robot` and `DriveControl` (see "Drive").
- Everything else came from `dev` as is: `DriveManager`/`DirectDrive`/`PedroDrive`, the `EdgeDetector`
  API, `OuttakeControl` (same buttons, now a `connect` list, plus PsiKit logging), beam sensors / ball count /
  single-shot mode, and the Pollen math in `DetectedBall`.

## 14. Known gaps and TODOs

- The new MainTeleOp (2026-11-15) has **only been unit-tested, not run on the robot**. Things to watch there:
  whether a 5th ball can still get pulled in at 30% (the limit is 4), whether the last ball clears before the
  blocker closes.
- MainTeleOp: the alliance is picked by hand (gamepad 2 Start), not passed from autonomous. The no-auto start
  corner follows it and the close/far pick (since 2026-12-02, not yet tried on the robot).
- The ball count read 4 all the time on the robot (section 8, beam sensors). The sensor ports were fixed
  2026-11-17; recheck with Intake Sensor Test, and confirm `getState()` true really means blocked.
- The `ShooterData` tables cover 12.8–87.5 in. (ten rows, 2026-11-17), which spans the shooting zone. The measured
  values dipped at 48.5 → 54.6 in. where two runs meet; the user has since edited the 48.5 row (section 8). Only the red close Cell has been measured; the far Cell
  and blue are untested. The user is still collecting shot data and Cell positions.
- **Shoot on the move (started 2026-11-19).** Reviewed last year's version: `Outtake.computeLeadAdjustedVector`
  and `ShooterData.ShotTimeLUT` in the 2025 repo, branch `VF3LIX`. It aims the turret and picks RPM/hood for a
  "virtual target" = Cell − robot velocity × flight time, looping a few times because flight time depends on
  distance. The math is right, but its flight-time table was borrowed from another team (TurtleWalkers) and
  isn't monotonic, its velocity deadband (`isRobotMovingForLead`) was never called, and it ignores delay.
  Plan agreed with the user, one step at a time: (1) check `follower.velocity()` is field-frame and how noisy it
  is at rest (MainTeleOp telemetry, added; **done 2026-11-19: field-frame confirmed on the robot, and the noise at
  rest is negligible**, so no rotation is needed and the deadband can be small); (2) measure our flight times with
  slow-motion video and add a shot-time table to `ShooterData` (**done 2026-11-19**); (3) add lead to `TurretAim`
  with Panels `leadEnabled`, a speed deadband, and a `leadScale` multiplier, used by MainTeleOp (**done
  2026-11-19, unit-tested only, not run on the robot**; see section 8, Turret); (4) tune by shooting while
  driving sideways, slowly first; (5) maybe a delay look-ahead and a top speed for auto shoot. Pedro 3.x: `follower.velocity()` gives `vx`, `vy` (in/s) and `omega`, from the Pinpoint's
  `getVelX/getVelY`.
- Nothing reads HuskyLens results in game logic yet (open/flipped hive side).
- No real autonomous routines or measured field poses.
- Turret: top speed is unmeasured (the user will measure it), and the analog encoder isn't used.
- Hood direction is unverified. The new light colors (0.333 orange, 0.500 green) haven't been checked on the robot.
- `config/` is empty, and the tuning constants are scattered across subsystems.
- `actions/StateMachines.java` is empty, and StateFactory is unused.
- Teach the CI test workflow to trigger on pushes to `main`/`dev` instead of `master`.

## 15. Open questions to ask the team

Record the answers above when you learn them.

- Field layout in the team frame (section 8): the Cell centers (red side; blue is mirrored), the Loading
  Zones, and the starting positions. **The team doesn't know these yet.**
- Which known spots the reset-pose buttons use (gamepad 2 A and X), and how TeleOp should pick the alliance.
