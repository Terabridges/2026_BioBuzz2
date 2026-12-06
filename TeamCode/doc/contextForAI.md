# Context for AI assistants

Read this first when working in this repo. It covers the game, the robot, the team's strategy, and how the
code fits together, so a new session doesn't have to rediscover them.

**How to keep it:** describe how things are **now**. When a value or behavior changes, edit it in place;
don't add "was X, then Y" history or dates (git has that). Keep a short *why* only where a choice looks odd
or someone might undo it. Exact tunable values live in the code; this file only quotes the ones that matter
for understanding.

---

## 1. Team and season

- **Team:** Terabridges, FTC team **18603**. **Season:** **BIOBUZZ** (2026–2027).
- **This repo** (`C:\Code\2026_BioBuzz2`) is the current robot code.
- **Last season** is `C:\Code\TeraBridges\2025_Decode` (GitHub `Terabridges/2025_Decode`, DECODE 2025–26),
  **branch `VF3LIX`**. Reference only (it also had ~3 in. balls, a shooter and a turret); don't edit it.
  `C:\Code\2025-decode` is another team's repo.
- The user builds big features step by step: implement only the piece asked for.

## 2. The game (BIOBUZZ presented by RTX)

Summary from a Competition Manual excerpt (Section 8, Game Overview V1) and secondary sources. **FIRST changes
rules through Team Updates; check the latest manual before relying on exact points or wording.**

- Two alliances of two teams. **30 s auto, 8 s transition, 2:00 driver-controlled**; Flowers open in the last
  60 s.
- **Pollen:** 40 per match, ~3 in. plastic balls, either alliance can score them.
  **Nectar:** 8 red + 8 blue alliance-colored balls (Limelight classes `red nectar` / `blue nectar`).

### Field

![AprilTag layout: red and blue scoring/audience tag IDs and which Cell each points to](images/biobuzz-apriltag-layout.png)

![Field grid: columns V–Z and rows 1–5, audience at the bottom](images/biobuzz-field-grid.png)

- **One hive per alliance**, at field center: **two Cells on a pivot**, one toward the audience (close) and one
  away (far). Robots launch into the **upward-facing Cell**; enough weight **tips** the hive so the other Cell
  faces up. Launching into the up Cell is the only legal way to tip. **8 Pollen tips a hive** (two loads of 4).
- **AprilTags (36h11): 4 per Cell**, visible **only while that Cell faces up**. They move with the hive, so
  they can't be used for localization.

  | Alliance | Far Cell ("scoring" tags) | Close Cell ("audience" tags) |
  | --- | --- | --- |
  | Red (left of center, seen from the audience) | 30–33 | 34–37 |
  | Blue (right of center) | 42–45 | 38–41 |

- **Grid:** 6×6 tiles of 24 in. Columns V–Z are the seams left to right, rows 1–5 the seams from the audience.
- Each tip unlocks one more Nectar, brought in by the human player through the **Loading Zone**; below 60 s all
  remaining Nectar can come in. Spilled elements must reach the floor before anyone collects them.
- **Flowers (4):** open in the final 60 s. The alliance whose Nectar is top-most owns it and scores every
  element in it; bottom-most Nectar earns a 5-point bonus. **Garden:** 1 point per element.

### Scoring and ranking

| Action | Points |
| --- | --- |
| Hive tip | **20** |
| Element left in an up-facing Cell at match end | 2 each |
| Element in an owned Flower | 2 each |
| Bottom-Nectar bonus in a Flower | 5 |
| Element in the Garden | 1 each |
| Leave (auto) | 3 |
| Park in the Loading Zone (end of auto, and end of match) | 5 each time |

RP: win 3, tie 1. **Pollinator RP:** 1 for 4 tips, another for 7 tips. 1 RP for 16 combined leave + park
points.

### Rules that shape the code

- **A robot may control at most 4 elements.** `Spinner`'s ball count is clamped to 0–4; intake must not
  pull in a 5th. Hoarding is a major foul.
- Nectar into a Flower before the last 60 s is a major foul per element.

## 3. Strategy

- **We score only by shooting Pollen into our own hive's up-facing Cell to tip it.** Don't propose other
  scoring mechanisms unless asked. Extra points without new mechanisms: leave, park, Pollen left in our Cell.
- **Never shoot at the other alliance's hive.**
- **Turret aiming uses odometry, not vision:** the Pinpoint pose plus the Cell's field position (`TurretAim`).
- **The Cell aimed at depends on which half the robot is on** (y < 72 → close Cell), with a band, even if that
  Cell is tipped down: you can't shoot the far Cell from the audience half or vice versa.
- **HuskyLens** is meant to tell which Cell is open (its tags are visible) — mostly for auto, not used yet.
  **Limelight** finds Pollen on the floor (neural detector) for auto-intake.

## 4. Repo and workflow

- **Git flow:** `feature/*` → `dev` (PR) → `main` only when competition-ready. **Never commit or push unless
  asked; never add Claude co-author or "Generated with" lines.**
- Android Studio / Gradle, FTC SDK 12.0.0, Gradle 9 / AGP 8.13. Team code is in `TeamCode`; **don't edit
  `FtcRobotController/`** (copy samples out).
- **Deploy:** `deploySloth` (Sloth hot reload). Afterwards `pushRobotConfigXml` pushes
  `TeamCode/src/main/res/xml/ivy_config.xml` to `/sdcard/FIRST/` on the Control Hub via adb, so **the XML in
  the repo is the robot's config**.
- **Unit tests:** `./gradlew :TeamCode:testDebugUnitTest` (JVM, `returnDefaultValues = true`). **Don't run
  them unless the user asks.** 3 `MechanismLifecycleTest` shooting tests fail: their fake flywheel reports
  speed through `getVelocity()`, but `Shooter` measures it from encoder position. Tests that call
  `Shooter.update()` microseconds apart set `minSampleMs` and `voltageRefreshMs` to 0 (restore in `@After`).
- **CI:** `.github/workflows/tests.yml` runs the tests on PRs; its push trigger is `master`, which this repo
  doesn't use.

| Library | Used for |
| --- | --- |
| Pedro Pathing (`revhub` 3.0.1, `tuning` 1.0.1) | Follower, Pinpoint localizer, mecanum, Foresight path following, autotuners |
| FTCLib core 2.1.1 | `PIDFController` (flywheel), `InterpLUT` (shot tables) |
| Panels / Sloth (`com.bylazar`, `dev.frozenmilk`) | `@Configurable` live-tunable `public static` fields, `JoinedTelemetry`, hot reload |
| PsiKit 0.2.0 (`org.psilynx.psikit`) | `Logger.recordOutput` logging, RLOG files (AdvantageScope style) |
| StateFactory 0.3.9 | State machines (Two Tip auto) |

Pedro here is the 3.x API: `follower.pose()`, `follower.manual(...)`, `ManualDrive.fieldCentric`,
`pose.x()/y()/heading()`. Older examples (`getPose()`, `setTeleOpDrive`) won't match.

## 5. Hardware map (`ivy_config.xml`, robot "Ivy")

| Name | Type | Hub / port | Owner |
| --- | --- | --- | --- |
| `front_left`, `back_left` | goBILDA motors | Expansion 0, 1 | drive |
| `front_right`, `back_right` | goBILDA motors | Control 0, 1 | drive |
| `transfer` | motor | Expansion 2 | `Transfer` |
| `spinner` | motor | Control 2 | `Spinner` (intake roller) |
| `flywheel` | motor (**two motors wired to one port**) | Control 3 | `Shooter` |
| `ramp_left`, `ramp_right` | servos | Control 0, 1 | `Ramp` |
| `turret_left`, `turret_right` | servos (paired) | Control 2, 3 | `Turret` |
| `blocker` | servo | Control 4 | `Transfer` |
| `hood` | servo | Control 5 | `Shooter` |
| `light_left`, `light_right` | goBILDA RGB lights (servo ports) | Expansion 0, 1 | `Lights` |
| `distance_1`..`distance_4` | digital beam sensors | Expansion digital 0, 2, 4, 6 | `Spinner` |
| `turret_left_analog` | analog (turret servo feedback) | Expansion analog **1** (the second pin of the 0–1 connector) | `Turret` |
| `pinpoint` | goBILDA Pinpoint | Control I2C **bus 1** | Pedro localizer |
| `limelight` | Limelight 3A | USB | `Vision` |
| `huskylens` | HuskyLens (I2C) | **not in the XML**, loaded with `tryGet` | `Vision` |

- **I2C gotcha:** in the config XML **`bus` is the physical I2C port; `port` is the slot on that bus**. The
  Pinpoint line is `port="0" bus="1"`. `port="1" bus="0"` means I2C 0 and gives "error communicating with
  pinpoint". (`summerbot_config.xml`, the old summer bot, still has that wrong line; don't use that file.)
- **Unconnected REV digital inputs read true**, so a wrong digital port looks like a blocked beam sensor.

## 6. Code layout

Package root `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` (rules in
[teamcodeOrganization.md](teamcodeOrganization.md)).

```text
actions/       Action interface (start/update/isFinished/stop) + ShootAction, CollectAction, EnableShootingAction
autonomous/
  framework/   AutoCatalog, AutoMenu, AutoConfig, AutoContext, AutoRoutine, Alliance, StartSide
  paths/       FieldLandmarks, FieldPoses, TwoTipPaths, AutoPaths, StallProtectedPathAction
  routines/    TwoTipRoutine, ShootPreloadRoutine, DoNothingRoutine
config/        RobotGeometry (robot size, wall gap)
control/       gamepad → subsystem, one Control per mechanism (drive, intake, outtake, vision)
opmodes/       teleop/MainTeleOp, autonomous/ (Auto Select, Auto Path Test), tests/
pedro/         Constants (follower config), FollowerManager, Tuning + procedures
subsystems/    Robot, Subsystem, drive/, intake/, outtake/, vision/
utility/       Utility.clamp, EdgeDetector, AbsoluteAnalogEncoder, BulkReadClock, driveUtility/,
               intakeUtility/, shooterUtility/ (ShooterData, TurretAim), visionUtility/
```

## 7. Architecture and conventions

- **`Subsystem`:** `init()`, `update()`, default `stop()` and `logPsiKitData()`.
- **Pending-write pattern:** public setters only store a target; **hardware is written only in `update()`**,
  and servos only when the value changed. Follow it in new subsystems.
- **`Robot`** holds `intake` (`Ramp` + `Spinner` + `Transfer`), `outtake` (`Shooter` + `Turret` + `Lights`),
  `vision`. `Robot.update()` runs `outtake.updateShooting(ballCount)` **then** `intake.updateCommands(outtake.isFiring())`,
  then each subsystem's `update()`. Call `robot.toInit()` at **Start**, so nothing moves during Init.
- **`Control` classes** (`update()`, `addTelemetry(t)`) turn gamepad input into requests; the decisions
  (when to fire, intake modes) live in `Outtake` and `Intake`, so autonomous actions share them.
- **Buttons** use `EdgeDetector` (fires on rising and/or falling edge). `OuttakeControl` uses a
  `connect(supplier, onPress[, onRelease])` list.
- **`stop()` methods use `try/finally`** so one failing motor doesn't keep the others from being zeroed.
- **`@Configurable` `public static` fields persist between OpModes** in one app session (e.g. `Shooter.stop()`
  resets `flywheelTargetRPM` because of this; MainTeleOp's alliance and start corner are remembered).
- **Bulk reads:** hubs use MANUAL caching. **With PsiKit logging, PsiKit already clears caches and bulk-reads
  every hub before `loop()`**, so user code must not clear them again (that forces a second read and makes
  code see different values than the log). `BulkReadClock` gives the time of the loop's bulk read.
- `Vision` is a singleton (`Vision.getInstance(hardwareMap)`; keeps the first `HardwareMap`).
- Style: `//---------------- Hardware ----------------` section markers; private "core" methods write hardware;
  comments explain units and *why*.

## 8. Mechanisms

### Drive and localization

- **`Drive` interface:** `robotCentric(forward, right, turn)` / `fieldCentric(...)`, **positive = forward, right,
  clockwise**. `PedroDrive` negates right and turn because Pedro is left/counterclockwise positive.
- **`DriveManager(Backend.DIRECT | PEDRO)`** owns the drivetrain. `initialize(map, resume)` at INIT builds the
  follower (a fresh **Pinpoint calibrates during INIT, so the robot must be still in its start spot before
  INIT**); `start()` at START begins manual driving. `follower()` and `resumedFromAuto()` are available.
- **Drive motors: no encoders, `RUN_WITHOUT_ENCODER`, float (not brake).** Left FORWARD, right REVERSE.
- **`DriveControl`:** left stick moves, right stick X turns. **Turning is scaled to max 0.8** (`maxTurn`).
  **Slow mode (LB held) halves driving only; turning keeps its speed** (`slowTurnScale` 1.0). Optional
  `Rates` expo curve (MainTeleOp has it off).
- **Field-centric:** stick forward = field **+x** (toward the right wall), which is away from the red driver,
  who stands at the left wall. **On blue the driver stands at the right wall facing the other way, so
  `setFieldCentricFlipped(true)` negates forward/right** (turn unchanged). MainTeleOp sets it from the
  alliance. The corner doesn't matter: the robot's heading comes from the pose — but that means **a wrong
  start pose makes field-centric (and the turret) wrong**.
- **Pedro / `Constants`:** `Follower(PinpointLocalizer, Mecanum, Foresight)`. Pod offsets x −6.34, y −2.60 in.,
  both reversed. Max velocity ~84.9 in/s forward, ~69.0 strafe (autotuned).
- **`FollowerManager`** is the only class that updates/stops a follower. A competition auto that ends cleanly
  hands its follower (and pose) to TeleOp (`FollowerManager.forTeleOp`); otherwise TeleOp builds a fresh one.
- **Team field frame (Pedro):** inches, 0–144, heading radians CCW from +x. **(0, 0) is the audience-side left
  corner seen from the audience; +x along the audience wall to the right, +y away from the audience.** Seams
  V–Z → x 24…120, rows 1–5 → y 24…120, center (72, 72).
- **Red ↔ blue** in TeleOp and `TurretAim` is a **mirror across x = 72** (`x → 144 − x`, heading → π − heading),
  so a close Cell stays close. Auto start poses instead use `FieldPoses.rotateForOppositeAlliance` (180° about
  the center). Which is right for the real field isn't confirmed (section 14).
- **Wall gap rule:** every pose against a wall is moved *away* from it by `RobotGeometry.wall` (1 in.).
- `PoseLogging` converts to FTC center-origin meters for logs (`ftcX = 72 − pedroY`, `ftcY = pedroX − 72`,
  heading + 90°); carried over from DECODE, not checked against BIOBUZZ.

### Intake (`Ramp`, `Spinner`, `Transfer`, `Intake`)

- **Spinner** (intake roller, REVERSE, brake): in +0.98, out −0.98.
- **Ramp** (two servos, left reversed, right = left + 0.024): down 0.475, up 0.695 (clamp 0.475–0.7 on the left).
  **`init()` writes nothing**; `rampUp` starts false, so the first A press raises it.
- **Transfer** motor (FORWARD, float) carries Pollen to the shooter. **Blocker** servo closed 0.495, open 0.63
  (clamp 0.49–0.65); `init()` closes it.
- **`Intake.updateCommands(firing)`** picks one mode each loop, in priority order:
  1. **OUTTAKING** (driver LT): spinner and transfer full reverse.
  2. **FIRING** (`outtake.isFiring()`): blocker open, spinner + transfer at `firePower` (0.75, Panels).
     *Why below 1.0:* at full power a 4-ball dump takes ~200 ms and the flywheel dips stack.
  3. **INTAKING** (driver RT / `CollectAction`): spinner full; transfer full with 0 balls, **12% once there's
     1+ ball**. **FULL** (4 balls): spinner 30%, transfer 20%, so balls are held without jamming the blocker.
  4. Otherwise stopped, blocker closed.
- **Ball count** (`Spinner.updateBallCount()` + `RealTimeBallFilter`): counts sensors blocked right now
  (`getState()` true = blocked; sensor 1 = entry, 4 = at the blocker). While the spinner runs, two adjacent
  blocked sensors count as one straddling ball. The filter takes the most common count of the last 7.
  `isFull()` = 4.

### Shooter (`Shooter`)

- **Flywheel:** two motors on Control 3 (one `flywheel`, REVERSE, `RUN_WITHOUT_ENCODER`, float), one ELC
  Encoder V2, 4000 ticks/rev, 1:1 (`encoderSign` flips direction).
- **RPM comes from encoder position, never `getVelocity()`:** the hub reports velocity as 16-bit ticks/s (max
  32767 ≈ 490 RPM here), so it overflows at shooting speed. RPM = Δposition / Δtime over at least
  `minSampleMs` (15), timed with `BulkReadClock`.
- **Control:** FTCLib PIDF on RPM (`p` 0.0025, `f` 0.000228, `i` = `d` = 0) × battery compensation
  (12 V / lowest hub voltage, re-read every 250 ms because `getVoltage()` is a separate hub command).
  Output clamped 0–1. **The PID only runs on loops with a new RPM sample** (running it every loop spiked D).
- **Near-target cap** (on): within `nearTargetBandRPM` (150) of the target, power ≤ `nearTargetMaxPower` (0.8),
  to avoid overshoot that sends the last ball long.
- **Recovery boost** (off: `recoveryBoostEnabled` false): when RPM drops more than 60 below target, use
  `recoveryBoostPower` (0.8) if the PID asks for less. At 1.0 it overshot after 4-ball dumps.
- `isAtRPM(tol)`; `isShotSpeedSettled()` (in the window for `shotSettleTimeMs`, used by Test Shot and auto preloads).
- **Hood** servo 0.39–0.82, `init()` sets 0.76. Not verified that a higher position raises the hood.
- Logs `Shooter/RPM`, `Shooter/Power`, `Shooter/RecoveryBoost`, `Shooter/NearTargetCap` every loop.
- **Shot tables:** `utility/shooterUtility/ShooterData` (FTCLib `InterpLUT`, distance in inches → RPM, hood,
  flight time). **`ShooterData.java` is the source of truth; the user hand-tunes rows**, so read the file rather
  than copying values here. Current RPM/hood rows are the teammate's retune (git `b7def4a`, 22.6–87.5 in.,
  red close Cell) with hand edits marked in the code. The flight-time table was measured from slow-motion video
  and smoothed so it always rises. End rows at 0 and 1000 in. hold the tables flat outside the data;
  `InterpLUT.get()` throws at the ends, so getters return `INVALID` (−2) outside 0 < d < 1000. Hood 0.82
  (`hoodMax`) is reached from ~68 in., after which only RPM rises.
  - **Graphs:** `python TeamCode/doc/tools/plot_shooter_data.py` (repo root) redraws
    [shooter-rpm.png](images/shooter-rpm.png), [shooter-hood.png](images/shooter-hood.png),
    [shooter-shot-time.png](images/shooter-shot-time.png) using FTCLib's real `InterpLUT`. Needs matplotlib,
    a JDK, and FTCLib in the Gradle cache. Rerun after editing the tables.
  - Caveats: the retune was collected with the `TurretAim` target shift **on** (now off), and the flight times
    with older tables. A fresh table with the current setup has been suggested.

### Turret (`Turret`)

- **Two servos on one gear**, `turret_left` / `turret_right` (right = left − 0.008). PWM range extended to
  **500–2500 µs**. **Servo 0–1 = 480° of turret** (one servo turn through 3:4 gears); **0.5 points straight
  back** (`turretStartAngleDeg` 180), `init()` goes there.
- **Both servos stay 0.04 inside each end** (`turretEndMargin`; left 0.048–0.96, right 0.04–0.952, ~440° of
  turret). *Why:* 0 and 1 sit right at the servo's own position-sensor wrap (the encoder wraps at about −0.004 and
  1.021). When the turret was carried past it (2026-12-05 12:05 rlog: at 0.98 during a ~150°/s clockwise robot
  turn, the encoder jumped from 3.15 V to 0.28 V in one loop), the servo thought it was at the other end, drove
  the wrong way and stalled until pushed back by hand. Don't widen the range back to 0–1.
- **Every move is rate-limited:** `update()` steps the commanded position toward the target at `turretVel`
  (default **1.0 servo units/s = 480°/s**, about the servos' top speed; manual 0.3). *Why:* the servo takes the shortest way, so a command
  0.5+ ahead of the real position spins it the wrong way across 0/1. `init()` is the only direct write.
- **Servo writes are skipped below 0.25° of turret change** (`writeDeadbandDeg`): each write is a separate hub
  command, and writing both servos every loop while tracking cost ~2.6 ms per loop. The command still steps
  every loop; the servos can sit up to 0.25° from it.
- **`aimAt(angleRad)`** (robot frame, CCW+): `positionFor` maps the angle to a servo position; near forward two
  positions a full turn apart point the same way, and it picks the in-range one closest to the current
  position, so the turret only swings around at the ends of its range (a ~335° "rollover").
- **Commanded vs real position:** `getTurretPos()` and `isTurretAtTarget()` use the commanded position,
  which runs **~70–100 ms ahead** of the real turret (a response delay, not a speed limit). At 0.8 the
  servos kept up; at 1.0 (2026-12-04 14:41 rlog) the real turret moved 420–540°/s against 480–530 commanded,
  so 1.0 is about their top speed, and full-speed moves run 30–70° behind. `getRealTurretPos()` is the measured one.
- **`isTurretNearTarget(tolDeg)` needs both** the command **and** the real turret within `tolDeg` turret
  degrees of the target (auto shoot uses 9°). Without a working encoder it checks only the command. The real
  position comes from the previous `update()` (one loop old).
- **Feedback encoder** (`turret_left_analog`, read in `Turret.update()`): **volts = `encOffsetV` (0.0121) +
  `encVoltsPerPos` (3.2202) × servo position**, fit from the 2026-12-04 14:23 rlog at rest. The whole 0–1
  range (480° of turret) is one encoder sweep with no rollover. At rest it matches the command within ~0.4°
  (median; 90% under 0.8°). Readings jump 20–60° for single samples while moving, so the real position is the
  **median of the last 3 good readings**. Readings outside 0.02–3.35 V are skipped (0 V = no wire; a few
  glitches read up to 3.46 V). With no good reading for 250 ms, `isEncoderOk()` is false and everything falls
  back to the command. Panels: `Turret.useEncoder` (true), `encOffsetV`, `encVoltsPerPos`. Recalibrate if the
  servo horn or gear mesh is moved.
- Logs `Turret/TargetPos`, `Turret/CommandPos`, `Turret/CommandLagDeg`, `Turret/EncoderVolts`,
  `Turret/EncoderOk`, `Turret/RealPos`, `Turret/RealErrorDeg` ((target − real) × 480); `Outtake` adds
  `Outtake/AutoFiring`, `ManualFiring`, `TurretNearTarget`. TeleOp telemetry's `Turret` line shows the real
  position.
- Assembly: [turret-servo-assembly-aligner.md](turret-servo-assembly-aligner.md). The Aligner/Verifier
  OpModes use old device names (`turretL`, `turretR`, `turretAnalog`, `floodgate`) that aren't in
  `ivy_config.xml`, so they crash on this robot until updated.

### Aiming math (`utility/shooterUtility/TurretAim`, no hardware)

- `update(pose, velocity)` each loop → `getTurretAngle()` (robot frame, CCW+), `getDistance()` (the table
  input), `getCell()`, `isInZone()`.
- **Red Cells: close (59.25, 56.2), far (59.25, 87.8)** (Panels; blue mirrored). Close/far picked from robot y
  with hysteresis (`cellSwitchY` 72 ± 6).
- **Turret pivot is 0.748 in. behind the robot center**, centered side to side (robot 16.4 × 15.2 in.).
- **Shoot on the move (lead):** aims at a virtual target = Cell − robot velocity × flight time, iterated 5×
  because flight time depends on distance. Both the turret and the RPM/hood use the led distance;
  `getRealDistance()` is to the real Cell. Panels: `leadEnabled`, `leadScale` (raise if shots land behind the
  direction of travel), `leadMinSpeed` (2 in/s). `follower.velocity()` is confirmed field-frame with
  negligible noise at rest. Ignores turning, latency, and turret slew time.
- **Target shift** (`targetShiftEnabled`, **off**): moves the aim point sideways when shooting at an angle.
  When on it also changes the table distance, so the tables must match.
- **Shooting zone** (TeleOp auto shoot only): tile columns 2–4 from the alliance's side wall and the first
  32 in. from the wall behind the target Cell (red close: 24 ≤ x ≤ 96, y ≤ 32). Autonomous calls
  `Outtake.setZoneRequired(false)`.

### Lights

- Ball count: **0 off, 1–3 orange (0.333), 4 green (0.500)** (`Lights.colorForBallCount`). goBILDA scale:
  0.277 red, 0.333 orange, 0.388 yellow, 0.500 green, 0.611 blue, 1.0 white. Yellow looked too much like
  green on the robot. Only as right as the ball count.
- Mike's unmerged `origin/feature/migrateVisionToIVY` has its own `Lights.setLightsAuto(...)` (fault/ready
  colors); merging it will conflict here.

### Vision (`Vision`)

- **Limelight 3A**, pipeline 0: tx/ty/area, tag id, detector results. `DetectedBall` maps a detection's pixel
  center through a **homography** to a robot-relative offset, then to the field; `Cluster` groups balls and
  `getBestClusterPose(robotPose, offset)` returns an approach pose.
- **HuskyLens** (optional) runs `TAG_RECOGNITION` with **learned IDs 1–16, not printed tag numbers**
  (mapping: [huskylens-tags.md](huskylens-tags.md)). Nothing in game logic reads it yet.

## 9. MainTeleOp and driver controls

[gamepadControls.md](gamepadControls.md) is the team's control sheet. Keep it and this section matching the
code, and ask before assigning empty buttons.

**Gamepad 1**

| Input | Action |
| --- | --- |
| Left stick / right stick X | Drive (field-centric) / turn |
| LB (held) | Slow mode (driving ×0.5, turning unchanged) |
| RT / LT | Intake in / out |
| A | Toggle ramp |
| B | Toggle flywheel (off also stops auto shoot and a manual shot) |
| X | Toggle auto shoot (on also turns the flywheel on) |
| Y (hold) | Manual shot |
| D-pad down | Switch target Cell close ↔ far (starts close) |

**Gamepad 2**

| Input | Action |
| --- | --- |
| Start | Switch alliance, in INIT or during the match |
| X / A | **INIT:** pick the close / far start corner. **Match:** reset the pose to the close / far corner and clear offsets |
| Y | Switch target Cell close ↔ far (same as gamepad 1 D-pad down) |
| Back | Recalibrate the Pinpoint gyro (drive held 0.5 s; robot must be still) |
| D-pad up / down | Hood offset ±0.01 |
| D-pad left / right | Turret offset ±1° (left = CCW) |
| RB / LB | RPM offset ±25 |
| B | Clear offsets |

- **Alliance and start corner** are `private static` in MainTeleOp (start red, close), so they're remembered
  until the Robot Controller app restarts. The alliance isn't passed from auto.
- **Start pose without auto** (`startPose()`): red close is `startX/startY/startHeadingDeg` (8.58, 9.19, 90°);
  blue mirrors x, far mirrors y (heading −90°). Matches `FieldPoses.allianceCorner(alliance, far)`, which the
  match resets use. After an auto the handed-off pose is kept.
- **Gyro recalibrate** (gamepad 2 Back, `recalibrateIMU()`; was Y until 2026-12-05) sets a new gyro zero but
  doesn't fix heading error already built up, so press it **with X or A** in the corner. X/A alone only set
  the pose.
- Telemetry goes to Panels + Driver Station every 200 ms. Loop sections are timed with PsiKit
  `Logger.timeMs` under `LoopTimes (ms)/...`.

### How shooting works (`Outtake.updateShooting`)

- **The turret tracks the Cell from Start.** While the flywheel is on, RPM and hood come from `ShooterData` at
  the (led) distance plus the gamepad 2 offsets; the hood is rewritten only when it moves > 0.002.
  Out-of-range distance (`INVALID`) → flywheel target 0.
- **Target Cell** (gamepad 1 D-pad down): the robot can't see which Cell is open, so the driver picks it. It
  doesn't change aiming; it only blocks auto shoot unless the Cell on the robot's half is the target.
- **Auto shoot** fires when: ≥ 1 ball, the robot's-half Cell is the target, in the zone, RPM within
  `rpmTolerance` (50), and turret within `turretToleranceDeg` (9°, command and encoder). **Then it dumps every ball**
  without rechecking RPM/turret (RPM dips after each ball), until empty, out of zone, target switched, or off.
- **Manual shot (hold Y):** turns the flywheel on and starts firing once RPM is within tolerance **and the
  turret is within `manualTurretToleranceDeg` (**40°**, command and encoder)**; then it fires until Y is let go
  (neither rechecked). Ignores ball count and zone. Telemetry shows what it's waiting on. *Why 40°, looser than
  auto:* manual should almost always fire, and only hold off when the turret is way off, e.g. mid-rollover
  (one manual shot in the 2026-12-04 logs fired 190° off).
- `isFiring()` is what makes `Intake` open the blocker and feed.

## 10. Autonomous

- **Entry points:** "Auto Select" (competition) and "Auto Path Test" (paths only, no `Robot`). Both use
  `AutoCatalog`. Menu: D-pad browses, A confirms, B back. After a routine is confirmed: D-pad left/right
  changes its wait (hive or partner, if it has one), and **X cycles the park spot** (`ParkSpot`: Bottom =
  audience end, Middle (default), Top = rear end; same field direction for both alliances). The wait and park
  choices carry over if another routine is picked.
- **Park** (`ParkPaths.parkPose`): x from `FieldPoses.RED_PARK` (~6.6 in. of the robot inside the zone).
  Bottom/Top move the robot along the zone so only `PARK_ZONE_OVERLAP_INCHES` (5) of its length is inside,
  leaving most of the 23 in. zone for the partner. Red y: 93.3 / 108 / 122.7; blue y: 21.3 / 36 / 50.7.
- **Park route** (`ParkPaths.plan`, planned in the Red frame, Blue rotated): at Bottom/Top the rest of the
  zone is treated as a partner robot (18 in. square against the wall, 2 in. past our parked robot). The direct
  route (via the side-Flower clearance point (36, 60) when starting in the audience half) is checked by
  sweeping our footprint along the Bezier with linear heading. If it would hit the partner (1 in. clearance),
  the route becomes a curve out to an entry point level with the park spot (~32 in. from the wall) and a
  straight slide in at the park heading (`Paths.path(curve, line)`). Starting past the partner's far end, the
  curve first swings out at that end, pushed farther out until it clears. Plot: `doc/park-paths.png`.
- Selection: alliance → start side (`AUDIENCE` / `REAR`) → routine. `AutoConfig` holds the start pose; every
  entry needs its own pose (no automatic mirroring).
- **Registered:** **Two Tip** (red, audience side): shoot preload → Garden collect → cross field → shoot →
  rear Flower collect → shoot → park, with stall-protected paths and shimmies while collecting. Every other
  slot is Do Nothing. `ShootPreloadRoutine` exists but isn't registered; Auto Preload Test runs the actions.
- **`AutoRoutine`:** nonblocking `start/update/stop`, `result()`. **Routines must not call `follower.update()`
  or `robot.update()`** — `BaseAutoOpMode` does. Mechanism steps go through
  `context.mechanismAction(robot -> ...)` so Path Test can skip them; such routines need `requiresRobot = true`.
- Actions: `ShootAction` (spin up, wait for ready, feed a batch; ball count = done), `CollectAction` (collect to
  a ball count), `EnableShootingAction` (aim + spin up continuously).
- **Preload and standard after-path shots share a 0.5 s delay** (Panels `ShootAction.postPathDelaySeconds`).
  During spin-up, preload also waits for the flywheel to stay within `Outtake.rpmTolerance` (50 RPM) for
  `Shooter.shotSettleTimeMs` (150 ms). Leaving the RPM window restarts the settling period. The preload's
  5 s shot timeout starts after the shared delay. On timeout the preload gets up to 1 s to feed without the RPM
  check while still requiring a valid Cell and turret alignment. Shot timeouts advance to the next planned step,
  and the route reports the timeout after its final park. Regular Two Tip's rear Flower recovery skips the after-path delay.
- To add an auto: measure the start pose into `FieldPoses`, add a paths class, a routine with its own state
  machine and timeouts, then register it in `AutoCatalog.ENTRIES`.

## 11. Test and calibration OpModes (`opmodes/tests`)

| Driver Station name | Purpose |
| --- | --- |
| Shot Data Collector | Build `ShooterData`: tune RPM/hood per distance, RB fires one ball, Y saves a row (telemetry paste lines + `/sdcard/FIRST/shotData/shotData_<time>.csv` with pose), gamepad 2 LB deletes the last. B switches alliance, X locks/tracks the turret; no slow mode. RT loads with the transfer at `loadTransferPower` 0.45. Its own start pose is (7.58, 8.19, 90°), without the wall gap |
| Test Shot | Like the collector but RPM/hood from the tables every loop; nothing saved |
| ShooterTunerPIDF | Tune flywheel PIDF in Panels |
| Flywheel Raw Encoder Test / Flywheel Encoder Diagnostic | Check the flywheel encoder (RB jogs at 0.15) |
| Turret Encoder Finder | Read all 4 analog ports on every hub (no config needed), show now/min/max, flag a port swinging > 0.3 V. A sweeps the turret, left stick moves it, B centers, Y resets |
| TurretServoAssemblyAligner / TurretServoVerifier | Mesh the paired turret servos (old device names, see Turret) |
| Intake Sensor Test | Raw beam states, change counters, ports, raw vs filtered ball count; RT/LT run the intake |
| Blocker Test / Ramp Test | Find blocker / ramp positions live in Panels; copy results into `Transfer` / `Ramp` |
| ServoLimitFinder / SETSERVO | Find servo limits, set default positions |
| Vision Snapshot Collector | Limelight training images |
| Drive Comparison Test | Compare DIRECT and PEDRO drive |
| Intake Drive Hold Test | Intake with drive-or-hold |
| Auto Path Test / Auto Preload Test | Auto paths without mechanisms / the auto shooting actions |
| MainTestTeleOp | Scratch TeleOp |

## 12. Logging

- **PsiKit costs almost no loop time:** its ~8.7 ms per loop is mostly the bulk read, which is needed anyway.
  With it turned off the full loop was still 20–30 ms (vs 20–27 ms with it), so keep it on for the rlogs.
  The loop is mostly hardware calls: bulk read ~6 ms, drive update (Pinpoint I2C + 4 motors) 6–10 ms,
  outtake 2.5–5 ms; each motor/servo write is ~0.5–1.5 ms.
- PsiKit (`@PsiKitAutoLog`, rlog port 5802) writes RLOGs to `/sdcard/FIRST/PsiKit/` on the Control Hub
  (pull with adb). It logs hardware reads every loop (e.g. `HardwareMap/flywheel/currentPos`) plus the
  `recordOutput` keys listed in the mechanism sections. MainTeleOp also logs the robot pose and velocity every
  loop: `Robot/X`, `Robot/Y`, `Robot/HeadingDeg`, `Robot/Vx`, `Robot/Vy`, `Robot/Speed` (in/s),
  `Robot/TurnRateDeg` (deg/s). (`PoseLogging`'s `Pinpoint/*`, `Localization/*` are only used by Intake Drive
  Hold Test.) Gamepads are logged as `/DriverStation/Joystick0|1/AxisValues` (6 big-endian floats: left x,
  left y, left trigger, right trigger, right x, right y — order inferred from the data) plus buttons.
- RLOG v2 format (for writing a parser): version byte 2; record type 0 = timestamp (big-endian double),
  1 = key definition (short id, short len, key, short type-len, type), 2 = value (short id, unsigned short len,
  bytes).

## 13. Known issues and TODOs

- **The 0.04 turret end margin is untried on the robot.** Check that the lockup (Turret section) is gone: in
  the rlog, `Turret/EncoderVolts` should never jump between ~3.2 V and ~0.3 V. If it still happens during fast
  turns, widen `turretEndMargin`.
- **The encoder-based turret on-target check is untried on the robot.** Watch whether auto shoot now waits
  noticeably longer (it can't fire while the robot turns fast), and check `Turret/RealErrorDeg` in the rlog.
- **The 40° manual-shot turret check is untried on the robot** (it should only hold off during rollovers
  and very fast turns). A servo-delay lead (aim the command ahead by aim rate × ~60–90 ms) was simulated to raise
  on-target time at 30–120°/s from ~0–10% to ~40–50%; not done.
- **Beam sensors:** the count once read 4 all the time (sensors on unwired ports, now 0/2/4/6), and in the
  2026-11-29 logs `distance_1` read blocked the whole time. Recheck with Intake Sensor Test and confirm
  `getState()` true = blocked.
- **Untried on the robot:** the four-corner TeleOp start, the light colors. Whether a 5th ball can still get
  pulled in at 30% hold power.
- Shot tables only measured for the red close Cell; far Cell and blue untested.
- Shoot on the move: tune `leadScale` by shooting while strafing; maybe add latency look-ahead and a max speed
  for auto shoot.
- Hood direction unverified. `config/` holds only `RobotGeometry`; tunables are spread across subsystems.
- CI push trigger says `master` instead of `main`/`dev`.

## 14. Open questions for the team

Record answers in the right section above when you learn them.

- Real Cell centers (red; blue mirrored?), Loading Zones, and starting positions in the team frame.
- Is blue a **mirror** of red (TeleOp, `TurretAim`) or a **180° rotation** (auto start poses)? The field
  diagram's wall zones look rotated.
- Should the alliance be passed from autonomous to TeleOp?
