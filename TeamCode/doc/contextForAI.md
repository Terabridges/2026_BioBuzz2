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

- **A robot may control at most 4 elements.** Ivy holds 4, in a touching line in slots 4 (shooter end) to 1
  (intake end), filled 4 first. `distance_2` broke and was removed (2026-12-08), so only slots 1, 3, 4 have
  beams: the count is blocked beams, clamped 0–3, and 3 (`Spinner.MAX_BALLS`) means 4 balls. Intake must not
  pull in a 5th. Hoarding is a major foul.
- Nectar into a Flower before the last 60 s is a major foul per element.

## 3. Strategy

- **We score only by shooting Pollen into our own hive's up-facing Cell to tip it.** Don't propose other
  scoring mechanisms unless asked. Extra points without new mechanisms: leave, park, Pollen left in our Cell.
- **Never shoot at the other alliance's hive.**
- **Turret aiming uses odometry, not vision:** the Pinpoint pose plus the Cell's field position (`TurretAim`).
- **The Cell aimed at depends on which half the robot is on** (y < 70.75 → close Cell), with a band, even if that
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
  the repo is the robot's config**. The push runs `adb connect 192.168.43.1:5555` and then `adb -s <that> push`
  (over USB: `-ProbotSerial=<serial>`). *Why:* Sloth disconnects adb when it finishes, and a second adb device
  (an emulator) makes a plain push fail, so a deploy could install code but leave an old XML on the robot.
  **On 2026-12-10 a deploy from the stale `feature/integrateVisionForThreeTip` branch (pre-12-08 XML) put
  the beam sensors on the Expansion Hub: all beams read blocked and the light went green with no balls.**
  If every beam reads blocked, pull `/sdcard/FIRST/ivy_config.xml` and compare it with the repo first.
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
| `distance_1`, `distance_3`, `distance_4` | digital beam sensors | Control digital 0, 2, 3 | `Spinner` (`distance_2` removed 2026-12-08; `isSensor2Broken()` always false) |
| `turret_left_analog` | analog (**right** turret servo's feedback since 2026-12-08, despite the name) | Control analog 0 | `Turret` |
| `pinpoint` | goBILDA Pinpoint | Control I2C **bus 1** | Pedro localizer |
| `limelight` | Limelight 3A | USB | `Vision` |
| `huskylens` | HuskyLens (I2C) | Control I2C **bus 2** (`port="0" bus="2"`); loaded with `tryGet` | `Vision` |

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
- **Bulk reads:** MainTeleOp (and Turret Encoder Finder) set the hubs to MANUAL caching. **With PsiKit logging,
  PsiKit already clears caches and bulk-reads every hub before `loop()`**, so user code must not clear them
  again (that forces a second read and makes code see different values than the log). Without PsiKit,
  `BulkReadClock.update()` does the clear + read itself. **`BulkReadClock.getReadTimeNs(hub)` is the time
  right before that hub's read** (the hub copies its encoder counts early in the ~2 ms read, so this is a
  steady offset that cancels in Δposition/Δtime). With PsiKit every hub gets PsiKit's cycle timestamp, which
  is right before the first read: the Control Hub (PsiKit reads it first, then the Expansion Hub, ~3.5 ms).
  Until 2026-12-06 it was the middle of all reads, which in autos landed during the Expansion Hub's read,
  after the flywheel's counts were taken. The Control Hub's serial link has no hardware receive timestamps.
  **`BaseAutoOpMode`** sets MANUAL itself in `init()` and calls `BulkReadClock.update()` at the top of
  `init_loop()` and `loop()`, which works with or without PsiKit. (Pedro doesn't set a caching mode.)
  **Auto Select and Auto Preload Test have `@PsiKitAutoLog` (since 2026-12-06)**, to check auto shots;
  Auto Path Test doesn't. Logging costs auto loop time (~8 ms per loop in TeleOp).
- **SDK internals by reflection — `utility/DigitalModeCache`:** the SDK re-asks the hub for every digital
  pin's mode (input/output) whenever its remembered mode is over 500 ms old, a ~2 ms command per beam sensor
  twice a second. There's no setting for it, so `DigitalModeCache.apply(map)` (in the `Spinner` constructor,
  so every OpMode with the intake) sets the private `LastKnown.msFreshness` to infinity on each hub's
  `LynxDigitalChannelController.pins[i].lastKnownMode`. Checked against **FTC SDK 12.0.0**. **After an SDK
  update:** check the RobotLog for `DigitalModeCache` — "set to never expire on N pins" means it worked; a
  warning means the fields changed, and the code just runs as before with the spikes back. Only safe because
  no pin switches between input and output during an OpMode.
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
- **Team field frame (Pedro Visualizer):** inches, 0–141.5, heading radians CCW from +x. **(0, 0) is the audience-side left
  corner seen from the audience; +x along the audience wall to the right, +y away from the audience.** Seams
  V–Z → x 22.75…118.75, rows 1–5 → y 22.75…118.75, center (70.75, 70.75).
- **Red ↔ blue** in TeleOp and `TurretAim` is a **mirror across x = 70.75** (`x → 141.5 − x`, heading → π − heading),
  so a close Cell stays close. Auto routes use `FieldPoses.rotateForOppositeAlliance` (180° about the center).
  **Turret speed at the Cell switch (TeleOp):** `Outtake.cellSwitchTurretVel` 0.6 (288°/s; 0.4 at first, normal 1.0 = 480°/s)
  while the robot is within `TurretAim.cellSwitchBand` (±6 in.) of the center line, and until the swing after
  a Cell switch is within 2° of its target (the switch happens as the robot leaves the band). Added 2026-12-09:
  the full-speed swing snapped. Autos keep full speed. rlog `Aim/CellSwitchSlow`. Untried.
  **Blue turret offset:** `Outtake.blueTurretOffsetDeg` (**0** since 2026-12-12; was −3 = 3° right; Panels; TeleOp and autos, on top of the
  D-pad trim; rlog `Aim/AllianceOffsetDeg`). Added 2026-12-09 because blue shots went left while red looked
  fine. A stopgap: the mirror matches the CAD Cells, so the cause is more likely the blue pose/heading or the real
  Hive position. Check a blue rlog against a known robot position before trusting or growing it.
  **Preload RPM offset:** `Outtake.autoPreloadRpmOffset` (**−10**, Panels; added 2026-12-12) is added to the target
  RPM while the preload aim offset is on (the auto preload), on top of the table
  and D-pad RPM trim. Other auto shots and TeleOp are unaffected. rlog `Shooter/PreloadRpmOffset`.
  **Three Tip offsets** (added 2026-12-12, untried; Panels): its preload aims `Outtake.threeTipPreloadExtraTurretDeg`
  (**2°**) farther left than `autoPreloadTurretOffsetDeg` (so +8 total) and uses `threeTipPreloadRpmOffset` (**−15**);
  the later **start-side** shots (the ones with the preload aim offset on: tags-seen Side Flower shot and Garden
  shot) use `threeTipShotRpmOffset` (**−20**). Opposite-side shots (rear Flower, timed-out Side Flower, far-route
  Garden) get **no** RPM offset, as before (team: the high shots were the start-side ones). Both RPM offsets
  *replace* the −10 preload offset (no stacking). Same day it was −5/−15, then −15/−25 on every later shot. Start-side shots keep the plain +6° preload aim. `ThreeTipRoutine.start` sets
  `Outtake.setThreeTipShots(PRELOAD)`, the exit from SHOOT_PRELOAD sets `LATER`, `Outtake.init` resets to `OFF`.
  Why: Three Tip shots missed a bit high (team, 2026-12-12); a flat −20 on every shot was tried in code and reverted
  the same day. Its tags-seen route fires every volley from the ~51–53 in start-side spot (Two Tip Plus fires its
  later volleys from 32–42 in); firing itself (RPM dip, turret kick) matched Two Tip Plus in the 12-12 rlogs.
  rlogs `Shooter/AutoRpmOffset` (applied), `Auto/ThreeTipShots`.
  **Innate turret offset:** `Outtake.innateTurretOffset` (**0**; on 2026-12-12 it went +4, +2, then back to 0 because auto shots after the preload still went slightly left at +2; positive = left, degrees, Panels; both alliances, TeleOp
  and autos; rlog `Aim/InnateOffsetDeg`). Added 2026-12-10 as a permanent trim (tried +6, set back to 0): gamepad 2 B (`clearOffsets`) and
  OpMode start reset only the D-pad trim, never this. Total turret offset = D-pad trim + innate + blue offset
  (+ preload offset during the auto preload).
  **Auto preload offset:** `Outtake.autoPreloadTurretOffsetDeg` (**+6**: on 2026-12-12 it was moved opposite the innate offset (+2, +4, +6 as innate went +4, +2, 0) so the preload's total stays +6; was +6, then +4.5, briefly 0 on 2026-12-10; positive = left, Panels), added 2026-12-10. On only
  while `ShootAction.preload` runs (start to finish, incl. its 0.5 s delay; Two Tip, Two Tip Plus, Three Tip,
  Shoot Preload), via `Outtake.setPreloadAimOffset`. rlog `Aim/PreloadOffsetDeg`.
  **The team thinks the real field is a 180° rotation.** The TeleOp mirror still gives the same result: both
  Cells (y 54.93 / 86.57), the shooting zones and the start corners are symmetric about x = 70.75 *and*
  y = 70.75, and close/far is picked from the robot's y. Mirror vs rotation only matters for one-sided things
  (Loading Zone / park, Garden, Flowers), and auto already rotates those.
- **Wall gap rule:** every pose against a wall is moved *away* from it by `RobotGeometry.wall` (1 in.).
- `PoseLogging` converts to FTC center-origin meters for logs. The translated and rotated coordinates in inches
  are `ftcX = 70.75 − pedroY`, `ftcY = pedroX − 70.75`, and heading + 90°.

### Intake (`Ramp`, `Spinner`, `Transfer`, `Intake`)

- **Spinner** (intake roller, REVERSE, brake): in +0.98, out −0.98.
- **Ramp** (two servos, left reversed, right = left + 0.024): down 0.475, up 0.695 (clamp 0.475–0.7 on the left).
  **`init()` writes nothing**; `rampUp` starts false, so the first A press raises it.
- **Transfer** motor (FORWARD, float) carries Pollen to the shooter. **Blocker** servo closed 0.495, open 0.63
  (clamp 0.49–0.65); `init()` closes it.
- **`Intake.updateCommands(firing)`** picks one mode each loop, in priority order:
  1. **OUTTAKING** (driver LT): spinner and transfer full reverse.
  2. **FIRING** (`outtake.isFiring()`): blocker open, spinner at `intakeFirePower`, transfer at `transferFirePower` (0.6 and 0.65, Panels; one shared `firePower` 0.75 until 2026-12-10).
     *Why below 1.0:* at full power a 4-ball dump takes ~200 ms and the flywheel dips stack.
  3. **INTAKING** (driver RT / `CollectAction`): spinner full; transfer full with 0 balls, **12% once there's
     1+ ball**. **FULL** (count 3 = all beams = 4 balls, `Spinner.MAX_BALLS`): spinner 30%, transfer 20%, so balls are held without jamming the blocker.
  4. Otherwise stopped, blocker closed.
- **Ball count** (`Spinner.updateBallCount()` + `RealTimeBallFilter`): one ball per blocked beam, 1, 3 and 4
  (`Spinner.countBlockedBeams`; `getState()` true = blocked; sensor 1 = entry, 4 = at the blocker). The filter
  takes the most common count of the last 7. `isFull()` = 3 (`Spinner.MAX_BALLS`) = 4 balls. Sensor 2 is gone,
  so it always reads clear and a ball in slot 2 isn't seen: 2 and 3 balls both read 2. *Why no straddle rule:*
  it used to count two neighbouring blocked beams as one ball while the spinner ran. With sensor 2 gone that
  merged beams 3 and 4, so a full robot read 2 whenever the spinner turned (including FULL's 30% hold), and the
  light dropped from green (fixed 2026-12-09, untried on the robot).
  **Beam 1 only counts after staying blocked `Spinner.beam1HoldSeconds` (0.25 s, Panels; also for
  `areAllBeamsBlocked`).** *Why:* the 3rd ball rolling past beam 1 to slot 2 blocks it 30–150 ms while beams 3
  and 4 are already blocked; a real 4th ball blocks it 0.5 s or more (2026-12-09 TeleOp rlogs). Before the hold,
  a pass flashed the light green for a moment, and the Flower pickup could stop the intake mid-pass.

### Shooter (`Shooter`)

- **Flywheel:** two motors on Control 3 (one `flywheel`, REVERSE, `RUN_WITHOUT_ENCODER`, float), one ELC
  Encoder V2, 4000 ticks/rev, 1:1 (`encoderSign` flips direction).
- **RPM comes from encoder position, not `getVelocity()`:** the hub reports velocity as 16-bit ticks/s, which
  wraps every 65536 ticks/s (≈ 983 RPM here) at shooting speed. (Unwrapped with the position RPM it matched
  within ±12 RPM sd in the 14:23 rlog, ~±19 noise, ~25 ms behind: a fallback, not better.) A new sample is
  taken every `minSampleMs` (15) or more, timed with `BulkReadClock.getReadTimeNs(flywheelHub)`, the hub
  found by matching the motor controller's connection info. **Sliding window:** each new sample's RPM spans about
  `rpmWindowMs` (50), measured from the earlier sample whose age is closest to it, not just the newest
  interval. Being time-based, it's about the same at any loop time (3 intervals ≈ 51 ms in ~17 ms fast
  loops, 2 ≈ 48-56 ms in ~24-28 ms TeleOp loops). Before 2026-12-08 it used the newest sample *at least*
  50 ms old, so a 24 ms TeleOp loop jumped to 3 intervals (~72 ms). Most sample-to-sample noise is timing
  (the recorded read time is ~0.3 ms off from when the hub latched the encoder, ≈ 50 RPM over 17 ms), so a
  longer span cuts it: ±38 → ±17 RPM sd holding ~2200 in the 2026-12-06 Shooting Loop Time Test, for ~18 ms
  more lag on a falling dip. Faster loops alone make the reading noisier, not better. 0 = the old way.
- **Control:** FTCLib PIDF on RPM (`p` **0.005** since 2026-12-09, was 0.0025; `f` 0.000228, `i` = `d` = 0;
  untried on the robot, see the burst-misses note in section 13) × battery compensation
  (12 V / battery level, re-read every 500 ms from one hub, Control Hub first, because `getVoltage()` is a
  separate ~2–4 ms hub command and both hubs share the battery). **Compensation is only for a normal
  battery's slow 12–14 V level, not dips:** the level is the highest reading of the last 5 s
  (`voltageWindowMs`), clamped to 12–14 V (`compMinVolts`/`compMaxVolts`), so the factor is 0.857–1.0 and never
  boosts. *Why:* a reading taken mid-dip (motors starting) would be held for 500 ms and add power after the dip
  ended, pushing toward overshoot. The PID handles dips, since it sees the RPM drop.
  Output clamped 0–1. **The PID only runs on loops with a new RPM sample** (running it every loop spiked D).
  **Power changes under `flywheelWriteThreshold` (0.02) aren't written** (saves a ~1–2 ms hub command while
  holding speed); a change to 0 always is.
- **Near-target cap** (**off** since 2026-12-08, `nearTargetCapEnabled`): within `nearTargetBandRPM` (150) of the
  target, power ≤ `nearTargetMaxPower` (0.8). *Why off:* with `p` 0.0025 the PID only asks for > 0.8 when ~130+
  RPM low, so it trimmed ~0.05 for a loop or two at a dip's bottom and didn't touch the overshoot (which happens
  at 0.5–0.6 power). Single-ball recoveries (12-06/12-08 rlogs): dip ~125–170 RPM, bottom 15–200 ms after the
  drop starts (the ball keeps loading the wheel), back within 20 RPM in ~160–520 ms (median ~340), overshoot ~+5 to +48
  (median ~+22), average power 0.67. Slow recovery is the weak `p` plus the ball's load (more `p` also turns
  RPM noise into more power jitter). These numbers are all at `p` 0.0025.
- **Recovery boost** (off: `recoveryBoostEnabled` false): when RPM drops more than 60 below target, use
  `recoveryBoostPower` (0.8) if the PID asks for less. At 1.0 it overshot after 4-ball dumps.
- `isAtRPM(tol)`; `isShotSpeedSettled()` (in the window for `shotSettleTimeMs`, used by Test Shot and auto preloads).
- **Hood** servo 0.39–0.82, `init()` sets 0.76. A higher position raises the hood.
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
  - The tables take only the distance to the Cell, so the red-close data should carry over to the far Cell and
    to blue. Spot-check a few shots there, since the Cell centers aren't measured exactly.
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
- **Servo writes are skipped below 1° of turret change** (`writeDeadbandDeg`; 1° = 0.002 servo ≈ 4 µs of
  PWM): each write is a separate hub command, and writing both servos every loop while tracking cost ~2.6 ms
  per loop. The command still steps every loop, so a moving turret's servos can be up to 1° behind it. **Once
  the command holds still** (within 0.05° for 3 loops) it's written exactly once, so a stopped turret isn't
  left up to 1° off its aim. While tracking a moving robot the command changes by more than 1° most loops,
  so this mainly saves writes during slow tracking.
- **`aimAt(angleRad)`** (robot frame, CCW+): `positionFor` maps the angle to a servo position; near forward two
  positions a full turn apart point the same way, and it picks the in-range one closest to the current
  position, so the turret only swings around at the ends of its range (a ~335° "rollover").
  **No aim offset in code:** servo 0.5 must point exactly straight back. On 2026-12-06 it didn't (shots
  went left), so the team re-set the turret mechanically to 0.5 = straight back instead of adding an
  offset. Check it with ServoLimitFinder (`step` 0.002 ≈ 1°). The gamepad 2 d-pad trim (`OuttakeControl`)
  is the only live adjustment.
- **Commanded vs real position:** `getTurretPos()` and `isTurretAtTarget()` use the commanded position,
  which runs **~70–100 ms ahead** of the real turret (a response delay, not a speed limit). At 0.8 the
  servos kept up; at 1.0 (2026-12-04 14:41 rlog) the real turret moved 420–540°/s against 480–530 commanded,
  so 1.0 is about their top speed, and full-speed moves run 30–70° behind. `getRealTurretPos()` is the measured one.
- **`isTurretNearTarget(tolDeg)` needs both** the command **and** the real turret within `tolDeg` turret
  degrees of the target (auto shoot uses 9°). Without a working encoder it checks only the command. The real
  position comes from the previous `update()` (one loop old).
- **Feedback encoder** (`turret_left_analog`, read in `Turret.update()`): **volts = `encOffsetV` (−0.0288) +
  `encVoltsPerPos` (3.2202) × left servo position**. The whole 0–1 range (480° of turret) is one encoder sweep
  with no rollover. **Since 2026-12-08 the name is the RIGHT servo's feedback wire** on Control analog 0 (the
  team moved it off the Expansion Hub by wiring the other servo). With the left wire's offset (0.0121, fit
  2026-12-04: within ~0.4° median) it read ~5–7° low at rest, so autos never fired (2.5° tolerance; 19:46 and
  19:47 "Two Tip Plus" rlogs). Offset refit from the 19:28 TeleOp + those autos at rest (left 0.43–0.78), slope
  kept: within ~1.1°. Not yet checked outside 0.43–0.78. Readings jump 20–60° for single samples while moving, so the real position is the
  **median of the last 3 good readings**. Readings outside 0.02–3.35 V are skipped (0 V = no wire; a few
  glitches read up to 3.46 V). With no good reading for 250 ms, `isEncoderOk()` is false and everything falls
  back to the command. Panels: `Turret.aimUsesEncoder` (**false**), `encOffsetV`, `encVoltsPerPos`. Recalibrate if the
  servo horn or gear mesh is moved.
- **The aim check is command-only since 2026-12-08** (`aimUsesEncoder` = false). The encoder is still read and
  logged every loop, but reads **4–17° off while big motors draw current**: 12–17° during flywheel spin-up at full
  power (gone within one loop when power drops to hold), 4–9° whenever the spinner/transfer run (firing or
  intaking), one loop after they start, back one loop after they stop. Seen with both servos' wires and on both
  hubs, so it is electrical (likely ground shift), not turret motion. It blocked or delayed shots, and added
  little: the servo trails the command by 70–100 ms, a ball takes 170–400 ms from feed start to leaving, and the
  tolerances already pass the ~3° stop-short. Wiring ideas if it's wanted back: power connectors, an analog GND
  wire alongside the signal, shorter servo cables, flywheel motors on separate ports.
- Logs `Turret/TargetPos`, `Turret/CommandPos`, `Turret/CommandLagDeg`, `Turret/EncoderVolts`,
  `Turret/EncoderOk`, `Turret/RealPos`, `Turret/RealErrorDeg` ((target − real) × 480); `Outtake` adds
  `Outtake/AutoFiring`, `ManualFiring`, `TurretNearTarget`.
- Assembly: [turret-servo-assembly-aligner.md](turret-servo-assembly-aligner.md). The Aligner/Verifier
  OpModes use old device names (`turretL`, `turretR`, `turretAnalog`, `floodgate`) that aren't in
  `ivy_config.xml`, so they crash on this robot until updated.

### Aiming math (`utility/shooterUtility/TurretAim`, no hardware)

- `update(pose, velocity)` each loop → `getTurretAngle()` (robot frame, CCW+), `getDistance()` (the table
  input), `getCell()`, `isInZone()`.
- **Red Cells** at (58, 54.93) close and (58, 86.57) far (Panels, blue mirrored). Close/far picked from robot y
  with hysteresis (`cellSwitchY` 70.75 ± 6).
- **Turret pivot is 0.748 in. behind the robot center**, centered side to side (robot 16.4 × 15.2 in.).
- **Shoot on the move (lead):** aims at a virtual target = Cell − robot velocity × flight time, iterated 5×
  because flight time depends on distance. Both the turret and the RPM/hood use the led distance;
  `getRealDistance()` is to the real Cell. Panels: `leadEnabled`, `leadScale` (raise if shots land behind the
  direction of travel), `leadMinSpeed` (2 in/s). `follower.velocity()` is confirmed field-frame with
  negligible noise at rest. Ignores turning, latency, and turret slew time. **TeleOp only:** autos call
  `Outtake.setAutonomousAiming(true)`, which turns lead off for that OpMode's aim (`TurretAim.setLeadAllowed`,
  per instance so it can't carry into TeleOp). Autos fire only once slowed, and the lead switching off at 2 in/s
  made the aim jump ~3.4° as they fired; far-Cell shots started ~3° left (2026-12-06 auto rlog).
- **Target shift** (`targetShiftEnabled`, **off**): moves the aim point sideways when shooting at an angle.
  When on it also changes the table distance, so the tables must match.
- **Shooting zone** (TeleOp auto shoot only): tile columns 2–4 from the alliance's side wall and the first
  30.75 in. from the wall behind the target Cell (red close: 22.75 ≤ x ≤ 94.75, y ≤ 30.75). Autonomous calls
  `Outtake.setZoneRequired(false)`.

### Lights

- Ball count (blocked beams): **0 off, 1–2 orange (0.333), 3 green (0.500) = 4 balls, full** (`Lights.colorForBallCount`). goBILDA scale:
  0.277 red, 0.333 orange, 0.388 yellow, 0.500 green, 0.611 blue, 1.0 white. Yellow looked too much like
  green on the robot. Only as right as the ball count.
- Mike's unmerged `origin/feature/migrateVisionToIVY` has its own `Lights.setLightsAuto(...)` (fault/ready
  colors); merging it will conflict here.

### Vision (`Vision`)

- **Limelight 3A**, pipeline 0: tx/ty/area, tag id, detector results. `DetectedBall` maps a detection's pixel
  center through a **homography** to a robot-relative offset, then to the field; `Cluster` groups balls and
  `getBestClusterPose(robotPose, offset)` returns an approach pose.
- **HuskyLens** (optional) runs `TAG_RECOGNITION` with **learned IDs 1–16, not printed tag numbers**
  (mapping: [huskylens-tags.md](huskylens-tags.md)). Nothing in game logic reads it yet. **Reading it costs
  ~10 ms per loop (up to 120 ms)** over I2C, so MainTeleOp calls `vision.setHuskyLensEnabled(false)`; `stop()`
  turns it back on for the next OpMode (Vision is a singleton). Autos still read it.
  Measured in auto rlogs (2026-12-09 16:11/16:20, 2026-12-10 16:15; `LoopTimes (ms)/Vision/HuskyLens`): **median
  ~6–7 ms per loop, p90 ~8, p99 ~10–12, max ~15–19**; HuskyLens Path Test median ~11 ms. Limelight: ~0.1 ms.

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
- Telemetry text goes to Panels + Driver Station every 500 ms (`telemetryTextPeriodMs`; each refresh costs
  ~8–10 ms in that loop), and nothing is sent in between (no Panels graphs). **Trimmed 2026-12-08 to what the
  team picked:** INIT shows Alliance, the start corner/pose and where to place the robot; the match shows Loop
  time, Distance, Target Cell, Auto Shoot status, Offsets, Alliance, "CALIBRATING IMU" (only while
  recalibrating), Pose. Ask before adding lines back; the rlogs have the rest.
  `IntakeControl.addTelemetry` still exists for the test OpModes. Loop sections are timed with PsiKit
  `Logger.timeMs` under `LoopTimes (ms)/...`.

### How shooting works (`Outtake.updateShooting`)

- **The turret tracks the Cell from Start.** While the flywheel is on, RPM and hood come from `ShooterData` at
  the (led) distance plus the gamepad 2 offsets; the hood is rewritten only when it moves > 0.002.
  Out-of-range distance (`INVALID`) → flywheel target 0.
- **Target Cell** (gamepad 1 D-pad down): the robot can't see which Cell is open, so the driver picks it. It
  doesn't change aiming; it only blocks auto shoot unless the Cell on the robot's half is the target.
- **Auto shoot** fires when: ≥ 1 ball, the robot's-half Cell is the target, in the zone, RPM within
  `rpmTolerance` (50), and turret within `turretToleranceDeg` (9°, command only; **autos use
  `autoTurretToleranceDeg`, 4°** (2.5 until 2026-12-08: the turret stops ~3° short moving up into place), via `setAutonomousAiming`. If the turret never gets that close the shot
  waits until `ShootAction` times out and skips), and **in TeleOp only, robot speed ≤
  `Outtake.autoShootMaxSpeedInPerSec` (35 in/s, team's pick; 10, 7 and 15 tried first, Pinpoint velocity; added 2026-12-09, untried; telemetry
  "waiting: robot too fast") and turn rate ≤ `Outtake.autoShootMaxTurnDegPerSec` (35°/s, team's pick; 30 and 25 tried first, untried;
  "waiting: turning too fast")**. *Why a turn limit:* the turret trails its command ~85 ms and the aim check uses the
  command only, so turning at ω points the shot ~ω × 0.085 s off unnoticed (35°/s ≈ 3°). **Then it dumps every ball** without rechecking RPM/turret/speed (RPM dips after
  each ball), until empty, out of zone, target switched, or off. *Why the speed limit:* the team wants auto
  shoot to fire only when nearly stopped. 10 is a guess with no shot data behind it (15:40 rlog: most manual
  shots from a stop, three at 13–17 in/s); tune it in Panels. 15:40 TeleOp rlog, over the whole match: speed median 5.7 in/s,
  p75 20, p90 33, p99 50 (58% of the time at ≤ 10 in/s); turn rate median 2°/s, p75 12, p90 70, p99 190
  (82% of the time ≤ 30°/s; median 34°/s while actually turning); all 21 manual shots under 6°/s.
- **Manual shot (hold Y):** turns the flywheel on and starts firing once RPM is within tolerance **and the
  turret is within `manualTurretToleranceDeg` (**40°**, command only)**; then it fires until Y is let go
  (neither rechecked). Ignores ball count and zone. Telemetry shows what it's waiting on. *Why 40°, looser than
  auto:* manual should almost always fire, and only hold off when the turret is way off, e.g. mid-rollover
  (one manual shot in the 2026-12-04 logs fired 190° off).
- `isFiring()` is what makes `Intake` open the blocker and feed.

## 10. Autonomous

- **Entry points:** "Auto Select" (competition) and "Auto Path Test" (paths only, no `Robot`). Both use
  `AutoCatalog`. Menu: D-pad browses, A confirms, B back. After a routine is confirmed: D-pad left/right
  changes its wait (hive or partner, if it has one), and **X cycles the park spot** (`ParkSpot`: Bottom =
  audience end, Middle, Top = rear end; same field direction for both alliances). **Default park: Red = Bottom,
  Blue = Top** (`AutoConfig.defaultParkSpot`, since 2026-12-10; Middle before), the mirror of each other. The wait
  and park choices carry over if another routine is picked. **Routine order** (Red audience / Blue rear): Two Tip
  Plus, Three Tip, Park Only, Preload + Park, Two Tip (since 2026-12-10). The other side is unchanged: Park Only,
  Preload + Park, Two Tip (Delayed Start), Three Tip (Delayed Start).
- **Park** (`ParkPaths.parkPose`): x from `FieldPoses.RED_PARK` (~6.6 in. of the robot inside the zone).
  Bottom/Top move the robot along the zone so only `PARK_ZONE_OVERLAP_INCHES` (5) of its length is inside,
  leaving most of the 23 in. zone for the partner. Red y is about 92.1 / 106.75 / 121.4. Blue y is about 20.1 / 34.75 / 49.4.
- **Park route** (`ParkPaths.plan`, planned in the Red frame, Blue rotated): at Bottom/Top the rest of the
  zone is treated as a partner robot (18 in. square against the wall, 2 in. past our parked robot). The direct
  route (via the side-Flower clearance point (36, 60) when starting in the audience half) is checked by
  sweeping our footprint along the Bezier with linear heading. If it would hit the partner (1 in. clearance),
  the route becomes a curve out to an entry point level with the park spot (~32 in. from the wall) and a
  straight slide in at the park heading (`Paths.path(curve, line)`). Starting past the partner's far end, the
  curve first swings out at that end, pushed farther out until it clears.
  **Every route must also clear the nominal Hive frame by `HIVE_FRAME_CLEARANCE_INCHES` (4)** (added 2026-12-12:
  Blue Two Tip Plus parks to Top hit the frame corner in both 09:33/09:36 rlogs, ~(106, 44.5), at 35–43 in/s and
  ~130°/s turning, with only 0.6 in. planned / 1.2 in. odometry clearance, so the real frame reaches past the
  nominal box). The planner tries, in order: direct route turning over the whole curve, then turning by half its
  length; then the swing with the entry lead control point at 8 in. (arrive level), 4 in., or none, each with
  the full then half turn (`Plan.turnEnd`, passed to Pedro's `linear(start, end, endT)`); the first that clears
  the partner and the frame wins, else the roomiest (`Plan.clear` false). The footprint sweep models Pedro's
  heading by distance along the curve. That shot spot now gets no lead + half turn, 5.4 in. from the nominal
  frame (untried on the robot). Still tight (1–3 in.): parks that cross the field via (36, 60) to the far end of
  the zone (red Top / blue Bottom from the audience half), and from the Garden check spot.
- Selection: alliance → start side (`AUDIENCE` / `REAR`) → routine. `AutoConfig` holds the start pose; every
  entry needs its own pose (no automatic mirroring).
- **Registered:** **Two Tip** (red, audience side): shoot preload → Garden collect → cross field → shoot →
  rear Flower collect → shoot → park, with stall-protected paths and shimmies while collecting. Every other
  slot is Do Nothing. `ShootPreloadRoutine` exists but isn't registered; Auto Preload Test runs the actions.
- **Hive detection defaults ON** in the Selectable Auto menu (`AutoMenu.reset`; off by default for part of
  2026-12-10). Y toggles it. Off = no HuskyLens reads (saves ~6–7 ms per loop) and no Hive checks/waits.
- **Red audience / Blue rear Three Tip (detection on), reworked 2026-12-10** (Blue rear is the 180° mirror and runs
  the same route via `FieldPoses.forAlliance`): preload (audience Cell) → Side Flower collect
  → side check spot (~33, 43) looking at the **audience** Cell for up to **13 s** after arriving
  (`AutoConfig.THREE_TIP_HIVE_CHECK_SECONDS`; it is this entry's `maxHiveWaitSeconds`, so the menu D-pad adjusts
  it, shown as "Hive check timeout"). **Tags seen** (audience Cell up: the alliance tipped it back, or the preload
  never tipped it) → start-side shot → Garden → start-side shot → park. **Timed out** → opposite-side shot (rear
  Flower line-up) → park, no Garden. Path Test drives the tags-seen route. No settle step (13 s wait). The 27.5 s
  deadline park still applies. Three Tip no longer has the 4 s partner wait (either alliance). Detection off =
  Garden-first route with no wait.
  **Matched to Two Tip Plus (2026-12-10, after missed shots and the ramp hitting the wall):** the Side Flower
  is reached via `TwoTipPaths.sideFlowerLineup` with the ramp **up**, then the ramp lowers (0.2 s,
  `TwoTipRoutine.RAMP_LOWER_SECONDS`), then `TwoTipPaths.sideFlowerApproach` creeps in (it used to lower the ramp
  at the start pose, facing the audience wall). The approach ends **0.5 in. closer to the side wall** than Two Tip
  Plus's (`ThreeTipPaths.sideFlowerExtraTowardWallInches`, 2026-12-12, team's pick, untried; audience-start route
  only, via `TwoTipPaths.sideFlowerApproach(start, alliance, extra)`). Three Tip's `PickupMovement` Flower reset
  move backs up **1.5 in.** (`ThreeTipRoutine.FLOWER_PICKUP_BACKUP_INCHES`, 2026-12-12, untried; every Three Tip
  Flower pickup) instead of 1 in.; Two Tip/Two Tip Plus keep 1 in. **The Flower reset move barely moves:** it is a
  `follower.hold` with a 0.6 s leg limit, and in the 12-12 rlogs the 1 in. backup moved only 0.1–0.5 in. before
  timing out (5 of 5 runs), while the 2 in. recovery backup (a path, `backUpForFlowerShot`) moved the full 2 in. in
  ~0.43 s. **So Three Tip's Flower reset move now drives short paths** out and back
  (`TwoTipPaths.flowerResetMove`, Flower approach speed 0.3, heading held; `PickupMovement(..., flowerMovesByPath =
  true)`; 2026-12-12, untried). The 0.35 in. / 0.6 s leg checks are unchanged; Garden and Two Tip still hold a pose.
  Check the next Three Tip rlog for how far "Backing up at Side Flower" actually moves. **Side Flower recovery** (added 2026-12-12, untried; both Three Tip
  routes): like Two Tip Plus, if the Flower collect times out and the intake isn't full, it backs up 2 in.
  (`TwoTipPaths.backUpForFlowerShot`) with the ramp still down and keeps intaking 0.6 s
  (`TwoTipRoutine.FLOWER_RECOVERY_INTAKE_SECONDS`) before leaving (states Check / Back up / Keep intaking after
  Side Flower backup). The Hive check spot is still picked from where the intake stopped. Tags-seen shots use Two Tip Plus's start-side spot
  (`hiveCheckToStartSideShot`, ~(30, 11), facing the audience wall); timed out uses its opposite spot (rear Flower
  line-up). The Side Flower shot is `afterPath(…, skipEmptyBatch = true)` like Two Tip Plus. The Garden leg uses Two Tip
  Plus's start-to-Garden curve (control (19.5, 21); it was a straight line), but ends **2 in. deeper toward the
  side wall** (`ThreeTipPaths.gardenExtraTowardSideWallInches`): late in Three Tip the robot stopped at odometry
  x 8.2-8.8 vs Two Tip Plus's 6.4-6.7 and got 2 of 3 Garden balls (missed the corner one). Cause not certain:
  odometry drift after ~11 s of driving, or reaching the audience wall before the side wall.
  **Start-side shots use the preload aim offset** (6° since 2026-12-12, `Outtake.autoPreloadTurretOffsetDeg`; 2026-12-10): the
  tags-seen Side Flower shot and the Garden shot, via `ShootAction.afterPath(…, preloadAim)`. The timed-out
  opposite-side shot doesn't. Two Tip Plus's start-side shot still has no offset. **Two Tip Plus's final
  start-side shot** (Side Flower check saw the tags, `TwoTipPaths.sideFlowerCheckToStartSideShot`) stands **5 in.
  farther from the end wall** than the other start-side shots (8 in. gap vs 3; red (30.3, 16.2), blue (111.2, 125.3),
  ~48 in. from the Cell instead of ~52; team's pick 2026-12-12, untried). The Garden no-tip start-side shot and
  Three Tip's keep the 3 in. gap. The old
  `SIDE_FLOWER_TO_SHOOT` (40, 17, facing the side wall) is now used only by the Garden-first route.
- **Two Tip Hive checks (HuskyLens, `hiveDetectionEnabled`):** after the Garden, check the opposite-side tags.
  Seen means the preload tipped the Hive, so the Garden shot goes to the opposite side. Not seen means it
  missed: drive back and shoot the Garden balls at the start side. **Two Tip Plus checks the starting-side tags
  after the Side Flower only when the Garden check saw the tip** (`runStartSideHiveCheck`): seen = shoot the Side
  Flower balls at the start side, not seen = opposite side. After no tip it skips the check and shoots on the
  opposite side (2026-12-09: the start-side retry plus the check ran the final Side Flower pickup out of auto
  time). (Briefly reversed on 2026-12-10 by mistake, then put back.)
  After a no-tip start-side Garden shot, the cross to the rear Flower (`TwoTipPaths.toRearFlowerFacingFlower`,
  2026-12-10) turns to face the Flower (90°) along the way instead of arriving at the shooting heading and
  turning in place.
  Path Test always drives the check.
  Both checks poll `HuskyLensHiveTags.seesCell` every loop from the start of the drive to the check spot, latch
  the first sighting, and wait there up to `GARDEN_HIVE_WAIT_SECONDS` / `START_SIDE_HIVE_WAIT_SECONDS`: **both 1 s**
  since 2026-12-10 (were 2; the 18:51 side-spot check saw its tag 0.39 s after arriving).
  **The wait starts only once settled** (2026-12-10): robot under 1 in/s and real turret (encoder) within 2° of
  target (`Outtake.isTurretSettledOnTarget`), or 1 s after the path ends at most. Why: 19:07 rlog, the path ended at
  10.6 in/s, the robot took 0.6 s to stop, the 1 s ran out after 0.4 s of steady looking, and the tag (seen in the
  image center, not every frame at 20–30 px) showed up 0.2 s later. Status shows "settling" meanwhile. **Garden check spot moved 2026-12-10** to `TwoTipPaths.gardenHiveCheckPose`: the Side Flower
  check spot (~33, 43.4) mirrored onto the checked Cell, so ~(33, 98.1) for the rear Cell, 27.5 in. from its aim
  point, looking across from the side wall. The side is picked in the Red frame and then rotated for Blue (a
  same-day version picked it in the field frame, which put Blue's spot by its start-side Cell). Seen = drive to the old shot spot (`gardenOppositeShotPose`: rear
  Flower line-up moved along the line to the Cell: 4 in. toward it until 2026-12-12, now 1 in. away, backed up 5 in.
  because it was too close to the Hive) and shoot there; not seen = straight line back to the start-side shot.
  Why: 12-10 18:26 and 18:41 rlogs, Hive tipped, zero rear-Cell tags in 3.5 s at the old spot behind the Cell
  (~48.5, 113, turret on target), but ID 8 seen from beside the Hive (26, 77); the 12-06 range test read 100% at
  (31.9, 44.6), next to the side check spot. A 5 in. creep tried at 18:41 barely moved (hold steps too small) and
  was removed. **Switch:** `TwoTipPaths.gardenHiveCheckFromSide` (code only, default true); false = old spot
  behind the Cell (= opposite-side shot spot, shoots right there), same wait, no creep, curve back along
  the side wall after no tip. New paths clear the Hive frame by ~1.4–1.9 in. (chassis half-diagonal). **Auto rlogs (since
  2026-12-10):** `HuskyLens/LearnedIds`, `/X`, `/Y`, `/Width`, `/Height` (parallel arrays, px), `/TagCount`, `/Ready`;
  `Auto/State`, `Auto/HiveCheck` (active check or empty), `Auto/HiveCheckTargetSide`, `Auto/HiveCheckSeesTarget`. Range test (2026-12-06, audience Cell only): 67–100% of frames
  matched at 34–50 in.; the rear check pose was never range-tested.
- **`AutoRoutine`:** nonblocking `start/update/stop`, `result()`. **Routines must not call `follower.update()`
  or `robot.update()`** — `BaseAutoOpMode` does. Mechanism steps go through
  `context.mechanismAction(robot -> ...)` so Path Test can skip them; such routines need `requiresRobot = true`.
- **Flower ramp:** lowered before a Flower grab (`FlowerRamp.lower`). Leaving the rear/end-wall Flower calls
  `scheduleRaise`, which raises it 0.5 s later while the robot drives off; `TO_PARK` waits for that raise.
  **Side Flower (2026-12-10):** the 0.5 s raise hit the side Flower, so its departures use
  `scheduleRaiseAtCompletion(SIDE_FLOWER_RAISE_COMPLETION = 0.4)`: up once `Follower.completion()` of the
  departure path reaches 40% (by distance), or when that path ends, or 1 s if no path starts. Two Tip
  (`departSideFlower`) and Three Tip. In Two Tip the ramp now stays down through the 2 in. side Flower backup
  and recovery pickup (it used to go up 0.5 s into the backup) and goes up on the departure. Untried.
  **Timed park** (`BaseAutoOpMode`, 27.5 s, competition autos): ends the routine with `stopForDeadlinePark()`,
  which leaves a lowered ramp down, then raises it 0.5 s into the park drive. Until 2026-12-09 it used `stop()`,
  which raised the ramp at once while still at the Flower and hit it. `stop()` (Driver Station Stop, failures)
  still raises at once.
- Actions: `ShootAction` (spin up, wait for ready, feed a batch; ball count = done), `CollectAction` (collect to
  a ball count; full = 3 beams = 4 balls). **Garden and Flower pickups finish once full has held for
  `CollectAction.FULL_CONFIRM_SECONDS` (0.15 s; briefly 0.25 on 2026-12-09, lowered again once the beam 1
  hold added 0.25 s before full can read)**, even mid-move; Flower shuts the intake
  off during that wait, Garden keeps it at hold power. `PickupMovement` makes one reset move and comes straight
  back: **Garden strafes 2 in. left if not full 0.75 s after collecting starts** (2 in. since 2026-12-10, 1 in. on
  2026-12-09 (team's design); it used to be 1.5 in., on the count stalling, and also ran when already full); each leg (out, back) ends within 0.35 in. or after 0.6 s (0.4 s until 2026-12-10); Flower backs up 1 in. when the
  count stops rising for 0.75 s, `EnableShootingAction` (aim + spin up continuously).
- **Garden intake pose:** `FieldPoses.TwoTip.GARDEN` (**6.5**, **8.6**, 270°; x was 8.5 until 2026-12-10, moved 2 in. toward the side wall; ~2.1 in. past it), moved 0.6 in. away from the Garden wall on
  2026-12-10 (was y 8.0, ~1.2 in. past the wall; now ~0.6 in. past it; the far-route Garden poses match). The front touches at y ~9.19
  (robotHalfLength 8.19 + 1 in. wall). The approach is a `StallProtectedPathAction`: no 0.25 in. of progress
  for 0.35 s stops the drive, and a stall counts as arrived. Rlogs before the move: the robot stopped at red-frame
  y 9.7–11.4 (2026-12-09 16:11/16:20, 2026-12-10 16:15), and on 12-10 it bounced off the wall from 9.5 to 11.4
  before the stall check stopped it. Check the next rlog for where it stops (untried at 8.6).
- **Preload and standard after-path shots share a 0.5 s delay** (Panels `ShootAction.postPathDelaySeconds`; the
  preload had its own 0.75 s briefly on 2026-12-10). Spin-up from 0 RPM takes ~0.9–1 s, so the delay normally ends
  first. **Preload extra 0.2 s** (`Shooter.preloadReadyDelayMs`, added 2026-12-10): after the 150 ms settle, the
  flywheel must stay in the window 200 ms more before the preload feeds (350 ms in a row in all).
  During spin-up, preload also waits for the flywheel to stay within `Outtake.rpmTolerance` (50 RPM) for
  `Shooter.shotSettleTimeMs` (150 ms). Leaving the RPM window restarts the settling period. The preload's
  5 s shot timeout starts after its delay. On timeout the preload gets up to 1 s to feed without the RPM
  check while still requiring a valid Cell and turret alignment. Shot timeouts advance to the next planned step,
  and the route reports the timeout after its final park. Regular Two Tip's rear Flower recovery skips the after-path delay.
- To add an auto: measure the start pose into `FieldPoses`, add a paths class, a routine with its own state
  machine and timeouts, then register it in `AutoCatalog.ENTRIES`.

## 11. Test and calibration OpModes (`opmodes/tests`)

Since 2026-12-12 every TeleOp except MainTeleOp, Turret Center Check and Hood Limit Test is `@Disabled` (hidden on the Driver
Station). To use one again, delete its `@Disabled` line and redeploy.

| Driver Station name | Purpose |
| --- | --- |
| Shot Data Collector | Build `ShooterData`: tune RPM/hood per distance, RB fires one ball, Y saves a row (telemetry paste lines + `/sdcard/FIRST/shotData/shotData_<time>.csv` with pose), gamepad 2 LB deletes the last. B switches alliance, X locks/tracks the turret; no slow mode. RT loads with the transfer at `loadTransferPower` 0.45. Its own start pose is (7.58, 8.19, 90°), without the wall gap |
| Test Shot | Like the collector but RPM/hood from the tables every loop; nothing saved |
| Shooting Loop Time Test | How loop time affects shooting. Manual shot (hold Y) in a stripped loop: no drive/Pinpoint, no PsiKit, only the Control Hub bulk-read, no beam sensors, turret turned straight ahead at Start then left alone (point the robot at the Cell). D-pad picks FAST or a padded 15–40 ms loop. Per setting: dip depth, recovery time, overshoot, and made/missed (RB/LB, by hand). RPM/hood from `ShooterData` at Panels `distanceIn` (tape-measured; no odometry), plus gamepad 2 offsets like MainTeleOp (RB/LB RPM ±25, D-pad up/down hood ±0.01, B clears). Per-loop CSV to `/sdcard/FIRST/shotLoopTest/` at Stop |
| ShooterTunerPIDF | Tune flywheel PIDF in Panels |
| Flywheel Raw Encoder Test / Flywheel Encoder Diagnostic | Check the flywheel encoder (RB jogs at 0.15) |
| Turret Encoder Finder | Read all 4 analog ports on every hub (no config needed), show now/min/max, flag a port swinging > 0.3 V. A sweeps the turret, left stick moves it, B centers, Y resets |
| Turret Center Check | Check where the turret physically points at 0.5. Goes to 0.5 at Start; B back to 0.5 (offset cleared); gp1 D-pad left/right ±1 deg (left = CCW, like Main TeleOp). No aim/shot offsets (right servo keeps its -0.008 pair offset). Telemetry: offset, commanded pos, raw turret_left_analog volts |
| Hood Limit Test | gp1 A = hood to `Shooter.hoodMin`, Y = `Shooter.hoodMax`; D-pad up/down offset by `OuttakeControl.hoodOffsetStep` (like MainTeleOp's hood trim, but not held inside min/max, only 0-1); B = middle of min and max; X clears the offset. Direct servo writes, flywheel untouched. Telemetry: which limit, offset, commanded pos, min/max |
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

- **PsiKit costs almost no loop time:** its ~9 ms per loop is mostly the bulk read (5.6 ms: Control Hub
  2.0, Expansion Hub 3.5), which is needed anyway. With it turned off the full loop was still 20–30 ms, so
  keep it on for the rlogs.
- **Only the Control Hub is bulk-read** (`utility/ControlHubReads.apply(map)`, MainTeleOp and autos; added
  2026-12-08, not yet checked on the robot). Every input used is on the Control Hub; the Expansion Hub has
  only outputs (front_left, back_left, transfer, lights), so its ~3.5 ms read was wasted (2026-12-08 19:28
  rlog: 22.6 ms median loop). It sets the Expansion Hub to OFF caching (a stray read is fresh, ~1–2 ms, not
  stale), swaps PsiKit's private hub list for the Control Hub by reflection (PsiKit 0.2.0
  `PsiKitWrappedIterativeOpMode.psiKitSession` / `FtcLoggingSession.allHubs`; on failure it logs a warning
  and PsiKit reads both, as before), and has PsiKit skip encoder/velocity logging for the Expansion Hub motors
  (so `HardwareMap/front_left/currentPos` etc. are gone from the rlogs). **Check:** no
  `PsiKit/logTimes (us)/BulkPrefetch/addr2` in a new rlog. **If an input is moved back to the Expansion Hub,
  it reads slowly** (OFF caching) until this is changed.
- **TeleOp loop time** (2026-12-05 rlogs): **~16 ms standing still; 27–31 ms median (~35 Hz) while driving with
  the flywheel on**, p90 36–40, p99 50–56, max ~80. Almost all of it is hardware calls:
  - `DriveUpdate` 10–15 ms while driving: the Pinpoint I2C read is ~5.5 ms every loop (all it costs at rest;
    the SDK's Pinpoint driver already runs its I2C bus at 400 kHz), plus up to 4 drive motor writes of
    ~1–2 ms each.
  - Outtake ~5.5 ms: turret ~2.7 (both servos written while it moves), shooter 1.5–2.7 (flywheel power on
    each new RPM sample, voltage, hood).
  - Intake ~0.2 ms (writes only on mode changes); telemetry ~0 but 8–10 ms on each text refresh.
  - **Beam sensor spikes:** every ~0.5 s a beam sensor read took ~2 ms instead of ~0.03. The SDK's
    `getState()` first checks the pin's mode, and its cached mode expires after 500 ms (`LastKnown`
    default), so it re-asks the hub (`LynxGetDIODirectionCommand`). PsiKit's logging reads hit this too.
    **Fixed with reflection** (below).
  - These numbers are from before the write-caching changes in section 13.
- PsiKit (`@PsiKitAutoLog`, rlog port 5802) writes RLOGs to `/sdcard/FIRST/PsiKit/` on the Control Hub
  (pull with adb, see "Getting rlogs" below). It logs hardware reads every loop (e.g. `HardwareMap/flywheel/currentPos`) plus the
  `recordOutput` keys listed in the mechanism sections. MainTeleOp and the logged autos also log the robot pose and velocity every
  loop: `Robot/X`, `Robot/Y`, `Robot/HeadingDeg`, `Robot/Vx`, `Robot/Vy`, `Robot/Speed` (in/s),
  `Robot/TurnRateDeg` (deg/s). `Outtake.logPsiKitData()` also logs the aim: `Aim/Cell`, `Aim/TargetX|Y` (the
  Cell), `Aim/AimX|Y` (with lead), `Aim/TurretX|Y`, `Aim/DistanceIn`, `Aim/TurretAngleDeg`, `Aim/TurretOffsetDeg`
  (d-pad trim). Autos add `Auto/Routine`, `Auto/TimeS` and `LoopTimes (ms)/Follower|Routine|RobotUpdate`. (`PoseLogging`'s `Pinpoint/*`, `Localization/*` are only used by Intake Drive
  Hold Test.) Gamepads are logged as `/DriverStation/Joystick0|1/AxisValues` (6 big-endian floats: left x,
  left y, left trigger, right trigger, right x, right y — order inferred from the data) plus buttons.
- **Per-shot log** (added 2026-12-08, untried on the robot): `Outtake.trackShots()` runs
  `utility/shooterUtility/ShotDetector` on each new flywheel RPM sample while firing and for `shotTailMs`
  (300) after. It's math on the RPM already measured, no hardware calls. A shot = the RPM falling more than
  `dropRPM` (80) below the highest reading of the last `lookbackMs` (150); its **exit RPM** is that highest
  reading (reads ~15-25 high from noise). The next shot is only found after the RPM rises `rearmRiseRPM` (30)
  from its low, so a ball that hits while the RPM is still falling merges into the previous shot (fewer
  shots than balls in a burst = stacking). On each shot it logs `Shot/Count` (steps by 1 per ball),
  `Shot/BurstShot` (1 = first of that firing), `Shot/ExitRPM`, `Shot/TargetRPM`, `Shot/ExitErrorRPM`,
  `Shot/Hood`, `Shot/DistanceIn`, `Shot/BallsLeft` (filtered count, lags), `Shot/Manual`,
  `Shot/MsSinceFireStart`, `Shot/MsSincePrevShot` (−1 for the first). Logs only, not on telemetry.
  *Why:* misses high and low from the same spot (2026-12-08); match these against video of which balls missed.
- **Getting rlogs** (from the dev laptop):
  - The PC must be on the robot's Wi-Fi (the Control Hub is `192.168.43.1`). On any other network adb
    times out.
  - adb isn't on PATH; it's `C:/Users/beitl/AppData/Local/Android/Sdk/platform-tools/adb.exe`. If
    `adb devices` shows `offline`, run `adb disconnect` then `adb connect 192.168.43.1:5555`.
  - In Git Bash, prefix commands that take device paths with `MSYS_NO_PATHCONV=1`, or `/sdcard/...` gets
    rewritten to a Windows path. Newest first: `MSYS_NO_PATHCONV=1 adb shell ls -lt /sdcard/FIRST/PsiKit/`.
    Then `MSYS_NO_PATHCONV=1 adb pull /sdcard/FIRST/PsiKit/<file>.rlog <local dir>`.
  - Files are named `<OpMode>_log_<yyyyMMdd_HHmmss_SSS>.rlog` (e.g. `MainTeleOp_log_...`,
    `SelectableAuto_log_...`). Some files are 0 bytes and hold no data.
  - Most `RealOutputs/*` keys are written only when they change, so read a key's value at time t as its
    last value at or before t. Times count from the file's start; match time 0 is the first `true` in
    `OpModeControls/started`.
- RLOG v2 format (for writing a parser): version byte 2; record type 0 = timestamp (big-endian double),
  1 = key definition (short id, short len, key, short type-len, type), 2 = value (short id, unsigned short len,
  bytes).

## 13. Known issues and TODOs

- **Loop time is slow** (~30 ms while driving, p99 50+; numbers in section 12). It limits turret tracking
  and flywheel recovery. Changes made to cut it, **none measured on the robot yet**:
  - Drive: Pedro skips motor writes under `powerThreshold`, set to 0.02 in `Constants` (Pedro's default 0.01).
  - Flywheel: writes under `flywheelWriteThreshold` (0.02, ≈ 8 RPM of drift at p 0.0025, ≈ 4 at 0.005; was 0.01) are skipped.
  - Turret: 1° write threshold plus one exact write when it settles.
  - Battery voltage: one hub, every 500 ms. Telemetry text: every 500 ms. Autos now bulk-read.
  - HuskyLens not read in TeleOp (was ~10 ms per loop when plugged in).
  - **2026-12-06 14:23 rlog** (with these, minus the HuskyLens change): beam sensor spikes gone, telemetry
    p90 0.7 ms, but the typical loop barely moved (driving + flywheel median ~28 ms). Flywheel write caching
    rarely skips: the measured RPM wobbles ~±25 RPM at steady speed (~2100), which P turns into ~0.05 of power
    per sample. The RPM sliding window (`rpmWindowMs`, added after) should cut that by more than half;
    offline it let a 0.02–0.03 threshold skip ~55–70% of writes. Threshold raised to 0.02 with it; neither
    is tested on the robot yet.
  - Beam sensors: `utility/DigitalModeCache.apply(map)` (called in the `Spinner` constructor) uses Java
    reflection to make the SDK's remembered pin mode never expire (section 12 has the cause).
- **Burst misses (2026-12-09 TeleOp rlog + video, robot still at ~43 in, 4 balls per firing):** ~20 of 32
  scored; misses were short (low on the near rim). Video tracking: **ball 2 flies lowest in all 6 trackable
  bursts** (~30 px lower than ball 1 early in flight), ball 3 is about level with ball 1, ball 4 is often a bit low.
  Ball 2 leaves only ~60 ms after ball 1 (later gaps ~80–100 ms), and each firing starts with a fast 75–115 RPM
  drop in 20–50 ms, bigger than the later per-ball dips, so ball 2 likely hits the wheel at the bottom of ball 1's
  dip, faster than the PID can see it (50 ms RPM window + loop). The PID only reaches ~0.75–0.8 power during a
  burst (`p` 0.0025); f is right (steady power ≈ f × target). `Shot/*` merges a burst into 1 shot, so it can't
  separate balls. **`p` raised to 0.005** (untried). A boost triggered by ball 1's RPM drop can't reach ball 2: in
  this log a 25–60 RPM drop shows ~45–75 ms after ball 1 hits (the 50 ms RPM window), and pre-fire noise alone
  reaches ~50 below target. No beam flags ball 1 either: the balls touch, so beam 4 stays blocked until the
  last ball passes (~350–450 ms) and beam 1 clears ~140–270 ms after fire start. Untested ideas for ball 2: a
  time-based boost from fire start, lower `Intake.intakeFirePower`/`transferFirePower`, or a feed pause after ball 1.
- **The 0.04 turret end margin:** no lockups so far, but it hasn't run much. Keep checking that
  `Turret/EncoderVolts` never jumps between ~3.2 V and ~0.3 V; if it does during fast turns, widen
  `turretEndMargin`.
- **The encoder-based turret on-target check (now off, `aimUsesEncoder`) worked**, but auto shoot waited much longer and mostly fires
  only when the robot moves slowly (the real turret lags the command by ~70–100 ms). A servo-delay lead (aim
  the command ahead by aim rate × ~60–90 ms) was simulated to raise on-target time at 30–120°/s from ~0–10% to
  ~40–50%. **On hold:** the team wants to try lower loop times and better tuning first.
- **The 40° manual-shot turret check is untried on the robot** (it should only hold off during rollovers
  and very fast turns).
- **Untried on the robot:** the four-corner TeleOp start, the light colors. Whether a 5th ball can still get
  pulled in at 30% hold power.
- Shot tables only measured for the red close Cell; they should carry over (distance only), but spot-check the
  far Cell and blue.
- Shoot on the move: tune `leadScale` by shooting while strafing; maybe add latency look-ahead and a max speed
  for auto shoot.
- `config/` holds only `RobotGeometry`; tunables are spread across subsystems.
- CI push trigger says `master` instead of `main`/`dev`.

## 14. Open questions for the team

Record answers in the right section above when you learn them.

- Real Cell centers, Loading Zones, and starting positions in the team frame.
- Should the alliance be passed from autonomous to TeleOp?
