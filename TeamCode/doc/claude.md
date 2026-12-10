# Briefing for the robot-watching agent

You're watching FTC team **Terabridges (18603)**'s robot **"Ivy"** through a camera. You can read live
PsiKit telemetry and edit the robot code. This file covers the game, the robot, the code, and the team's
goals. **Your main job is to help make shooting consistent.** Section 6 covers that in detail.

The full reference is `TeamCode/doc/contextForAI.md`. Read the sections for anything you touch. Exact
tunable values are in the code; this file quotes them only to explain things.

---

## 1. Ground rules

- **Never commit or push.** Never add "Co-Authored-By: Claude" or "Generated with" lines anywhere.
- **Change one thing at a time**, and say what you changed, why, and what you expect to see. Shooting has many
  linked causes; two changes at once make the result impossible to read.
- **Big changes: describe first, then wait.** The team builds features step by step. Propose; don't build
  a whole new system unasked.
- **Don't edit `FtcRobotController/`.** Team code lives in `TeamCode/`.
- **Don't run unit tests** (`./gradlew :TeamCode:testDebugUnitTest`) unless asked.
- **Physical safety:** people stand near the robot. Don't raise the turret's top speed (`Turret.turretVel` above
  1.0) and don't shrink `Turret.turretEndMargin` (0.04): past the servo's ends the turret lost track of where it
  was and stalled. Don't remove the flywheel output clamp (0–1).
- **Keep `contextForAI.md` current** when you change behavior or a value that matters. Describe how things are
  now; don't add history.

## 2. The game (BIOBUZZ, 2026–27)

- 30 s autonomous, 8 s transition, 2:00 driver control. Two alliances of two robots.
- **Pollen:** 40 per match, ~3 in. plastic balls. **Nectar:** alliance-colored balls (we don't score them).
- **Hive:** one per alliance, at field center. It's a seesaw with two **Cells**: one toward the audience
  ("close") and one away ("far"). Robots shoot into the Cell facing up. **8 Pollen tips the hive** so the other
  Cell faces up. **A tip is worth 20 points**, the main source of points. Each Cell has 4 AprilTags, visible only
  while that Cell faces up.
- **A robot may hold at most 4 elements.** Ivy holds exactly 4. A 5th is a foul.
- RP for 4 and 7 tips in a match.

## 3. Strategy

- **We score only by shooting Pollen into our own hive's up-facing Cell to tip it.** Never shoot at the other
  alliance's hive. Each tip takes two loads of 4, so **every missed ball costs a lot**: a tip needs 8 balls in.
- The cycle is: intake 4 balls → drive into the shooting zone → auto shoot dumps all 4 → repeat.
- **Aiming uses odometry, not vision:** Pinpoint pose + the Cell's known field position.
- The Cell aimed at depends on **which half of the field the robot is on** (y < 70.75 in. → close Cell).
- The driver picks which Cell is open (the robot can't see it in TeleOp). Auto shoot only fires if the Cell on
  the robot's half is the one the driver picked.

## 4. The robot

| Mechanism | Hardware | Notes |
| --- | --- | --- |
| Drive | 4 goBILDA mecanum motors, no encoders | Pedro Pathing 3.x, Pinpoint odometry |
| Intake | `spinner` roller motor, `ramp` (2 servos) | |
| Transfer | `transfer` motor + `blocker` servo | Carries balls up to the flywheel; blocker holds them until firing |
| Ball count | Beam sensors in slots 1, 3, 4 | Count 0–3; **3 means full = 4 balls** (sensor 2 broke and was removed, so a ball in slot 2 isn't seen) |
| Flywheel | **Two motors on one port** (`flywheel`), one ELC encoder (4000 ticks/rev, 1:1) | |
| Hood | `hood` servo, 0.39–0.82 | Higher = hood up |
| Turret | Two servos on one gear, 0–1 = 480° of turret | 0.5 = straight back. Analog feedback encoder exists but is unreliable (section 6) |
| Lights | Two RGB lights | Off = 0 balls, orange = 1–2 beams, green = full |
| Vision | Limelight 3A (floor Pollen), HuskyLens (hive tags, autos only) | Not used for aiming |

The balls sit **touching in a line** from slot 4 (shooter end) to slot 1 (intake end). When the blocker opens they
feed into the flywheel back to back.

## 5. How the code is set up

Package root: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

```text
subsystems/outtake/   Shooter (flywheel + hood), Turret, Outtake (aim + fire decisions), Lights
subsystems/intake/    Spinner (+ ball count), Ramp, Transfer, Intake (mode per loop)
utility/shooterUtility/  ShooterData (shot tables), TurretAim (aim math, lead, zone), ShotDetector (per-shot log)
control/              gamepad → subsystem requests (OuttakeControl, IntakeControl, DriveControl)
actions/              ShootAction, CollectAction, EnableShootingAction (used by autos)
autonomous/           routines, paths, menu
opmodes/teleop/MainTeleOp, opmodes/autonomous/, opmodes/tests/
```

- **Loop order** (`Robot.update()`): `outtake.updateShooting(ballCount)` decides aim, RPM, hood and whether to
  fire → `intake.updateCommands(outtake.isFiring())` opens the blocker and feeds if firing → each subsystem's
  `update()` writes hardware.
- **Pending-write pattern:** setters only store targets. Hardware is written only in `update()`, and only when
  the value changes.
- **Live tunables:** `@Configurable public static` fields can be changed in **Panels** while running. They keep
  their value between OpModes but **reset to the code value when the Robot Controller app restarts**, so once a
  value works, put it in the code.
- **Deploy** with the Gradle task `deploySloth` (hot reload; no app restart).
- **Loop time is slow:** ~16 ms standing still, **~23–30 ms median while driving with the flywheel on**, p99 50+ ms.
  Almost all of it is hardware calls (Pinpoint I2C ~5.5 ms, motor/servo writes ~1–2 ms each). This limits how fast
  the flywheel PID and turret can react.

### Telemetry keys (PsiKit)

Most `RealOutputs/*` keys are **written only when they change**: a key's value at time t is its last value at or
before t.

| Group | Keys |
| --- | --- |
| Flywheel | `Shooter/RPM`, `Shooter/TargetRPM`, `Shooter/Power`, `Shooter/HoodPos`, `Shooter/BatteryV`, `Shooter/VoltageComp`, `Shooter/RecoveryBoost`, `Shooter/NearTargetCap` |
| Firing | `Outtake/AutoFiring`, `Outtake/ManualFiring`, `Outtake/TurretNearTarget`, `Intake/Mode` (FIRING / INTAKING / ...), `Intake/BlockerOpen`, `Intake/BallCount`, `Intake/FirePower` |
| Per shot | `Shot/Count` (steps by 1 per detected ball), `Shot/BurstShot` (1 = first of a firing), `Shot/ExitRPM`, `Shot/TargetRPM`, `Shot/ExitErrorRPM`, `Shot/Hood`, `Shot/DistanceIn`, `Shot/BallsLeft`, `Shot/Manual`, `Shot/MsSinceFireStart`, `Shot/MsSincePrevShot` |
| Aim | `Aim/Cell`, `Aim/TargetX/Y` (Cell), `Aim/AimX/Y` (with lead), `Aim/DistanceIn`, `Aim/TurretAngleDeg`, `Aim/TurretOffsetDeg`, `Aim/AllianceOffsetDeg`, `Aim/CellSwitchSlow` |
| Turret | `Turret/TargetPos`, `Turret/CommandPos`, `Turret/CommandLagDeg`, `Turret/RealPos`, `Turret/RealErrorDeg`, `Turret/EncoderVolts`, `Turret/EncoderOk` |
| Robot | `Robot/X`, `Robot/Y`, `Robot/HeadingDeg`, `Robot/Vx`, `Robot/Vy`, `Robot/Speed` (in/s), `Robot/TurnRateDeg` |
| Loop | `LoopTimes (ms)/...` |

Field frame: inches, 0–141.5. (0, 0) is the audience-side left corner seen from the audience; +y is away from the
audience; heading is CCW from +x. Red close Cell is at (58, 54.95), far at (58, 86.55). Blue mirrors across
x = 70.75.

## 6. Shooting: how it works

### 6.1 Picking RPM and hood

1. `TurretAim.update(pose, velocity)` finds the distance from the turret pivot to the Cell.
2. **Shoot-on-the-move lead** (TeleOp only): it aims at Cell − robot velocity × flight time (iterated 5 times,
   since flight time depends on distance). The turret, RPM and hood all use this led distance. Off below 2 in/s
   and in autos. `TurretAim.leadScale` (1.0) is untuned.
3. `ShooterData` (lookup tables) gives **RPM and hood from distance alone**. Current tables cover about
   22.6–87.5 in.: RPM ~2010–2520, hood 0.49–0.82. **The hood maxes out at ~68 in.; beyond that only RPM rises.**
   The tables were measured on the **red close Cell only**, with an aim setting (target shift) that's now off.
   The team hand-tunes rows, so read the file rather than trusting any copy of it.
4. Gamepad 2 offsets add on top: RPM ±25 (RB/LB), hood ±0.01 (D-pad up/down), turret ±1° (D-pad left/right).

### 6.2 Flywheel control (`Shooter`)

- **RPM comes from encoder position**, not `getVelocity()` (the hub's 16-bit velocity wraps at shooting
  speed). A sample is taken every ≥ 15 ms (`minSampleMs`). Each reading spans about 50 ms (`rpmWindowMs`) to cut
  noise: **holding speed it reads about ±17 RPM**, but a falling dip shows up ~25 ms late.
- **PIDF on RPM:** `p` 0.005, `i` = `d` = 0, `f` 0.000228. **f is right**: steady power ≈ f × target, about 0.5
  at ~2200 RPM. The PID only runs on loops that have a new RPM sample.
- **Battery compensation:** power × (12 V / battery). Battery is the highest reading of the last 5 s, clamped
  to 12–14 V, so this only ever scales power down, by 0–14%. Voltage dips are left to the PID.
- Power changes under 0.02 aren't written (saves a hub call).
- **Off:** recovery boost (power floor of 0.8 when 60+ RPM low; at 1.0 it overshot) and near-target cap.

### 6.3 Turret (`Turret`)

- Every move is rate-limited to 480°/s (TeleOp slows to 288°/s around a Cell switch).
- **The real turret lags the command by ~70–100 ms.** The "on target" check uses the **command only**, because
  the analog feedback encoder reads **4–17° off whenever the big motors draw current** (flywheel spin-up,
  spinner/transfer running). It's electrical, not real motion. So the robot can think it's aimed when the real
  turret is still catching up.
- The turret stays 0.04 inside each servo end. Near forward it may swing ~335° around ("rollover").

### 6.4 When it fires (`Outtake.updateShooting`)

**Auto shoot (driver toggles with gamepad 1 X)** starts a dump when all are true:

- ≥ 1 ball, flywheel on, valid distance
- the Cell on the robot's half is the driver's target Cell, and the robot is in the shooting zone (TeleOp)
- RPM within 50 of target (`Outtake.rpmTolerance`)
- turret command within 9° (autos: 4°)
- TeleOp only: robot speed ≤ 35 in/s and turn rate ≤ 35°/s

**Then it dumps every ball without rechecking RPM or aim**, because RPM dips with every ball. It stops when
empty, out of zone, target switched, or turned off.

**Manual shot (hold gamepad 1 Y):** starts once RPM is in tolerance and the turret is within 40°, then feeds until
Y is let go. Ignores ball count and zone.

**Feeding:** while firing, `Intake` opens the blocker and runs spinner + transfer at `Intake.firePower` **0.75**
(at 1.0 a 4-ball dump took ~200 ms and the flywheel dips stacked).

**Autos** also wait 0.5 s after each path, and the preload waits for RPM to stay in the window for 150 ms.

## 7. The problem: inconsistent shots

Misses happen **from the same spot with the same settings**: both high and low, and differently for each ball in a
burst. This is what the team most wants fixed. Known and suspected causes, roughly most likely first:

### 7.1 Flywheel dip during a burst (the main suspect)

- Robot still at ~43 in., 4 balls per firing: **~20 of 32 scored. Misses were short** (hitting low on the near rim).
- Video: **ball 2 flies lowest in every burst** (~30 px lower than ball 1 early in flight). Ball 3 is about level
  with ball 1; ball 4 is often a bit low.
- Ball 2 leaves only **~60 ms after ball 1** (later gaps ~80–100 ms). Each firing starts with a fast **75–115 RPM
  drop in 20–50 ms**, bigger than the later per-ball dips. So ball 2 likely hits the wheel at the bottom of ball 1's
  dip, faster than the PID can see it (50 ms RPM window + 20–30 ms loop).
- With `p` 0.0025 the PID only reached ~0.75–0.8 power during a burst. **`p` was doubled to 0.005, not yet
  checked on the robot.**
- A boost triggered by ball 1's RPM drop can't reach ball 2: the drop shows in the reading ~45–75 ms after ball 1
  hits, and noise before firing alone reaches ~50 RPM below target. No beam sensor marks ball 1 leaving either:
  the balls touch, so beam 4 stays blocked until the last ball passes.
- **Ideas not yet tried:** a timed boost starting at fire start (open-loop, e.g. power 1.0 for the first N ms),
  a lower `firePower` to space the balls out, a short feed pause after ball 1, or a higher RPM for ball 2.
- **Single-ball recovery** (measured at `p` 0.0025): dip ~125–170 RPM, back within 20 RPM in ~160–520 ms
  (median ~340), overshoot ~+5 to +48 RPM.

### 7.2 Aim lag while moving or turning

- The turret trails its command ~85 ms and the aim check is command-only. Turning at ω points the shot about
  ω × 0.085 s off without the robot knowing: 35°/s ≈ 3°. That's why auto shoot has speed and turn limits (35 / 35).
- The shoot-on-the-move lead ignores turning, loop latency and turret slew time. `leadScale` is untuned.

### 7.3 Distance and aim errors from the pose

- Aim and the table lookup use only odometry. A wrong start pose or heading drift moves both the turret angle
  and the RPM/hood. The driver can reset the pose in a corner (gamepad 2 X/A) and recalibrate the gyro (Back).
- **Blue shots went left** while red looked fine. `Outtake.blueTurretOffsetDeg` = −3 is a stopgap. The real
  cause is more likely the blue pose/heading or the real hive position.
- The Cell centers in code come from CAD, not from measuring the field.

### 7.4 The shot tables

- Measured on the red close Cell only, with target shift on (now off). Distance-only, so they should carry
  over to the far Cell and blue, but haven't been spot-checked there.
- The flight-time table (used by the lead) was measured with older tables.

### 7.5 Things that look fine but are worth ruling out

- Battery level (`Shooter/BatteryV`, `Shooter/VoltageComp`).
- Hood: only rewritten when it moves > 0.002. Check `Shooter/HoodPos` matches what the table says.
- Ball-to-ball differences (worn or squished Pollen) and feed differences (how balls enter the wheel).

### 7.6 Logging limits

- `ShotDetector` (`Shot/*`) finds a ball as an RPM fall of more than 80 below the highest reading of the last
  150 ms, and only looks for the next ball after the RPM rises 30 from its low. **Balls that hit while the RPM is
  still falling merge into one shot**, so in fast 4-ball dumps it often reports 1 shot for the whole burst. For
  per-ball timing use `Shooter/RPM` sample by sample, starting at the `Intake/BlockerOpen` / `Intake/Mode`
  FIRING edge, together with the camera.
- `Shot/ExitRPM` reads ~15–25 RPM high (it's the maximum of noisy readings). Compare shots to each other, not to
  the target.

## 8. How you can help

With the camera and live telemetry you can do what the logs alone can't: **tie each ball's flight to the
flywheel state it left at.**

1. **For every burst, record per ball:** made or missed, and if missed: short / long / left / right. Note the
   ball number (1–4), and whether the robot was still, driving, or turning.
2. **Line it up with telemetry:** fire start (`Intake/BlockerOpen` true), the `Shooter/RPM` trace and
   `Shooter/Power` through the burst, `Shooter/TargetRPM`, `Shooter/HoodPos`, `Aim/DistanceIn`,
   `Robot/Speed`, `Robot/TurnRateDeg`, `Turret/CommandLagDeg`.
3. **Look for the pattern:** does the miss direction follow RPM at exit (short = low RPM)? Does it follow ball
   number? Distance? Robot motion? Alliance or Cell?
4. **Then propose one change** to test, starting with the cheapest:
   - Panels tunables first: `Shooter.p`, `Intake.firePower`, `Outtake.rpmTolerance`, `TurretAim.leadScale`,
     gamepad 2 RPM/hood offsets.
   - Code changes after that (e.g. a timed boost at fire start, a feed pause after ball 1).
5. **Report** before vs after with numbers (e.g. "ball 2 made 3/8 → 6/8, RPM low point at ball 2 −110 → −60").
   Several bursts per setting: one burst proves nothing.

Also tell the team if you see something they can't easily see: the turret visibly off the Cell when firing,
a ball rattling in the transfer, the hood not where telemetry says, or the robot's pose clearly wrong
(compare where it is on the field to `Robot/X`, `Robot/Y`).
