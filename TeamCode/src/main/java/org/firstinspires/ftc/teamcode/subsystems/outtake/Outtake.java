package org.firstinspires.ftc.teamcode.subsystems.outtake;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.ShooterData;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.ShotDetector;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.psilynx.psikit.core.Logger;

@Configurable
public class Outtake implements Subsystem {

    //---------------- Subsystems ----------------
    public Shooter shooter;
    public Turret turret;
    public Lights lights;


    //---------------- Software ----------------
    public static double rpmTolerance = 50;
    public static double turretToleranceDeg = 9;
    // Autonomous fires only when the real turret is this close (setAutonomousAiming). 9 let far-Cell auto shots
    // start ~3° left while the turret was still catching up (2026-12-06 auto rlog). The encoder reads within
    // ~1-1.5° of the command at rest, so much tighter could stall a shot until ShootAction times out.
    // 2.5 until 2026-12-08: with the right servo's encoder the turret stops ~3° short when it moves up into
    // place (~0.5-1° past moving down), so at 2.5 the 20:08 auto never fired from its second spot.
    public static double autoTurretToleranceDeg = 4;
    // Manual shots (gamepad 1 Y) only refuse to start when the turret is way off, e.g. mid-rollover (one manual
    // shot in the 2026-12-04 logs fired 190 deg off). Looser than auto so a manual shot almost always fires.
    // Uses the encoder's real position when it works.
    public static double manualTurretToleranceDeg = 40;
    // TeleOp auto shoot only starts a dump while the robot moves slower than this (inches/s, Pinpoint velocity).
    // Like the RPM and turret checks, it's checked at the start only; a dump that started keeps going. Autos
    // don't use it (setAutonomousAiming). 10 picked 2026-12-09 without shot data: in the 15:40 TeleOp rlog
    // most manual shots were from a stop and three at 13-17 in/s; median driving speed was ~3, p75 ~18.
    public static double autoShootMaxSpeedInPerSec = 35; // tried 10, 7 and 15 (2026-12-09); team picked 35
    // ...and turning slower than this (deg/s). The turret trails its command by ~70-100 ms, and the aim check
    // looks at the command only (aimUsesEncoder off), so turning at w points the shot off by about w x 0.085 s
    // without anything noticing: 30 deg/s ~ 2.5 deg. 15:40 TeleOp rlog (2026-12-09): turn rate under 30 deg/s
    // 82% of the time, median 34 deg/s while turning; every manual shot was fired under 6 deg/s.
    public static double autoShootMaxTurnDegPerSec = 35; // tried 30 and 25 (2026-12-09); team picked 35: ~3 deg
    // Extra turret angle on blue only, degrees, positive = counterclockwise (left), like the D-pad trim.
    // -3 = 3 deg right, added 2026-12-09 because blue shots went left (red looked fine). A stopgap: the
    // cause (blue pose/heading, or the real Hive vs the CAD Cells) isn't known yet. Applies to TeleOp and autos.
    // Set to 0 on 2026-12-12 (the innate offset went to +4 for both alliances, later back to 0).
    public static double blueTurretOffsetDeg = 0;
    // Permanent extra turret angle on both alliances, degrees, positive = counterclockwise (left), like the
    // D-pad trim. Unlike the D-pad trim, gamepad 2 B (clear offsets) and OpMode start don't reset it; change it
    // in Panels or here. Added 2026-12-10 (tried +6, set back to 0; +4 on 2026-12-12, then +2, then back to 0 the
    // same day: shots after the auto preload still went slightly left at +2). Applies to TeleOp and autos, on top of
    // the blue offset (blue total = innate + blueTurretOffsetDeg).
    public static double innateTurretOffset = 0;
    // Extra turret angle for the auto preload shot only, degrees, positive = counterclockwise (left). On from
    // ShootAction.preload's start to its end (setPreloadAimOffset), on top of the other offsets. Added 2026-12-10.
    // 6, then 4.5 on 2026-12-10; on 2026-12-12 2, then 4, then 6 as the innate offset went +4, +2, 0, keeping the
    // preload's total at +6 (it looked right there)
    public static double autoPreloadTurretOffsetDeg = 6;
    // Flywheel RPM added while the preload aim offset is on (setPreloadAimOffset: the auto preload), on top of
    // the shot table and the D-pad RPM trim. Negative = slower. Added 2026-12-12 (briefly applied to every auto
    // shot). Not used in Three Tip: its threeTip*RpmOffset values replace it.
    public static double autoPreloadRpmOffset = -10;
    // Three Tip only (setThreeTipShots, added 2026-12-12). Its preload aims this much farther left than
    // autoPreloadTurretOffsetDeg (degrees, positive = left), and its RPM offsets replace autoPreloadRpmOffset
    // (they don't stack): threeTipPreloadRpmOffset for the preload, threeTipShotRpmOffset for the later shots
    // from the start-side spot (the ones with the preload aim offset on). Opposite-side shots get no offset.
    public static double threeTipPreloadExtraTurretDeg = 2;
    public static double threeTipPreloadRpmOffset = -15; // -5 at first (2026-12-12)
    public static double threeTipShotRpmOffset = -20; // -15, then -25 on every later shot (2026-12-12)
    // TeleOp turret speed (servo units/s; 1.0 = 480 deg/s, the normal speed) while the robot is inside
    // TurretAim.cellSwitchBand (6 in. either side of the center line) and until the swing after a Cell switch
    // finishes. The switch itself happens as the robot leaves the band, so the band alone wouldn't slow the
    // swing. The full-speed swing to the other Cell snapped (2026-12-09). Autos keep full speed.
    public static double cellSwitchTurretVel = 0.6; // 288 deg/s; 0.4 at first (2026-12-09)
    private static final double HOOD_DEADBAND = 0.002;
    private enum AutomaticFireRequest { NONE, AT_SPEED, AT_SETTLED_SPEED, WITHOUT_SPEED_CHECK }
    /** Which Three Tip offsets apply: none (other routines, TeleOp), the preload's, or the later shots'. */
    public enum ThreeTipShots { OFF, PRELOAD, LATER }

    private final ShooterData shooterData = new ShooterData();
    private final TurretAim aim = new TurretAim(Alliance.RED);
    private Supplier<Pose> pose;
    private Supplier<Velocity> velocity;
    private TurretAim.Cell targetCell = TurretAim.Cell.CLOSE;
    private boolean trackingEnabled;
    private boolean zoneRequired = true; // TeleOp; autonomous turns it off (setZoneRequired)
    private boolean autonomousAiming; // set by setAutonomousAiming
    private boolean preloadAimOffset; // set by setPreloadAimOffset
    private ThreeTipShots threeTipShots = ThreeTipShots.OFF; // set by setThreeTipShots
    private boolean flywheelEnabled;
    private AutomaticFireRequest automaticRequest = AutomaticFireRequest.NONE;
    private boolean confirmingEmpty;
    private boolean manualRequested;
    private boolean automaticFiring;
    private boolean manualFiring;
    private double rpmOffset;
    private double hoodOffset;
    private double turretOffsetDeg;
    private double lastHood = Double.NaN;
    private TurretAim.Cell lastAimCell;
    private boolean cellSwingActive; // the turret is still swinging to the Cell just switched to

    // Per-shot logging (ShotDetector): only math on the RPM already measured, no hardware calls
    public static double shotTailMs = 300; // balls already on their way still count after feeding stops
    private final ShotDetector shotDetector = new ShotDetector();
    private int lastBallCount;
    private boolean wasFiring;
    private long lastFiringNs;
    private long burstStartNs;
    private long lastShotNs;
    private int shotCount;
    private int burstShots;
    //---------------- Constructor ----------------
    public Outtake(HardwareMap map) {
        shooter = new Shooter(map);
        turret = new Turret(map);
        lights = new Lights(map);
    }

    //---------------- Methods ----------------

    public void setMotionSource(Supplier<Pose> pose, Supplier<Velocity> velocity) {
        this.pose = pose;
        this.velocity = velocity;
    }

    /**
     * Whether automatic firing needs the robot inside TurretAim's shooting zone. On by default (TeleOp auto shoot);
     * autonomous turns it off because each routine already decides where it shoots from.
     */
    public void setZoneRequired(boolean required) { zoneRequired = required; }

    /**
     * Autonomous aiming: no lead for robot motion (autos fire only once slowed, and the lead switching off
     * made the aim jump as they fired) and autoTurretToleranceDeg instead of turretToleranceDeg. Each OpMode
     * makes its own Outtake, so this never carries into TeleOp.
     */
    public void setAutonomousAiming(boolean on) {
        autonomousAiming = on;
        aim.setLeadAllowed(!on);
    }

    private double fireTurretToleranceDeg() {
        return autonomousAiming ? autoTurretToleranceDeg : turretToleranceDeg;
    }
    public boolean isZoneRequired() { return zoneRequired; }

    public void enableTracking(Alliance alliance) {
        aim.setAlliance(alliance);
        trackingEnabled = true;
    }

    /** Keep updating aim, RPM and hood from odometry until shooting is disabled. */
    public void enableShooting(Alliance alliance, TurretAim.Cell cell) {
        enableTracking(alliance);
        setTargetCell(cell);
        setFlywheelEnabled(true);
    }

    public void setTargetCell(TurretAim.Cell cell) {
        if (targetCell != cell) automaticFiring = false;
        targetCell = cell;
    }

    public TurretAim.Cell getTargetCell() { return targetCell; }
    public TurretAim getAim() { return aim; }

    public void setShotOffsets(double rpm, double hood, double turretDeg) {
        rpmOffset = rpm;
        hoodOffset = hood;
        turretOffsetDeg = turretDeg;
    }

    public void setFlywheelEnabled(boolean enabled) {
        flywheelEnabled = enabled;
        if (!enabled) {
            stopFiring();
            manualFiring = false;
        }
    }

    public boolean isFlywheelEnabled() { return flywheelEnabled; }
    public boolean isAtShotSpeed() { return shooter.isAtRPM(rpmTolerance); }
    public boolean isAutomaticFiring() { return automaticFiring; }
    public boolean isManualFiring() { return manualFiring; }
    public boolean isFiring() { return automaticFiring || manualFiring; }

    /** Allow automatic feeding once the shot is ready. Intake applies the feed request. */
    public void requestFire() { automaticRequest = AutomaticFireRequest.AT_SPEED; }

    public void requestFireAtSettledSpeed() { automaticRequest = AutomaticFireRequest.AT_SETTLED_SPEED; }

    /** Preload fallback skips the speed check for starting feed. */
    public void requestFireWithoutSpeedCheck() { automaticRequest = AutomaticFireRequest.WITHOUT_SPEED_CHECK; }

    /** Let an active automatic feed continue while the shot action checks for a sustained empty reading. */
    public void setConfirmingEmpty(boolean confirmingEmpty) { this.confirmingEmpty = confirmingEmpty; }

    public void stopFiring() {
        automaticRequest = AutomaticFireRequest.NONE;
        automaticFiring = false;
        confirmingEmpty = false;
    }

    public void setManualFireRequested(boolean requested) { manualRequested = requested; }

    public void stopShooting() {
        trackingEnabled = false;
        setFlywheelEnabled(false);
        manualRequested = false;
        try {
            shooter.stop();
        } finally {
            turret.stop();
        }
    }

    /** Real turret (encoder when it reads) within tolDeg of its target: settled for a HuskyLens Hive check. */
    public boolean isTurretSettledOnTarget(double tolDeg) { return turret.isRealTurretNearTarget(tolDeg); }

    /** Whether the turret (real position when the encoder works) is close enough for a manual shot to start. */
    public boolean isTurretReadyForManual() { return turret.isTurretNearTarget(manualTurretToleranceDeg); }

    public boolean isReadyToFire() {
        return hasValidAutomaticShot()
                && isAtShotSpeed() && turret.isTurretNearTarget(fireTurretToleranceDeg());
    }

    private boolean isReadyForRequestedSpeed() {
        switch (automaticRequest) {
            case AT_SPEED: return isAtShotSpeed();
            case AT_SETTLED_SPEED: return shooter.isShotSpeedSettled(Shooter.preloadReadyDelayMs); // preload
            case WITHOUT_SPEED_CHECK: return true;
            default: return false;
        }
    }

    /** Robot speed in inches/s from the motion source, or 0 without one. */
    public double getRobotSpeed() {
        Velocity v = velocity == null ? null : velocity.get();
        return v == null ? 0 : Math.hypot(v.vx, v.vy);
    }

    /** Robot turn rate in degrees/s (either direction), or 0 without a motion source. */
    public double getRobotTurnRateDeg() {
        Velocity v = velocity == null ? null : velocity.get();
        return v == null ? 0 : Math.abs(Math.toDegrees(v.omega));
    }

    public boolean isMovingSlowEnoughToAutoShoot() { return getRobotSpeed() <= autoShootMaxSpeedInPerSec; }
    public boolean isTurningSlowEnoughToAutoShoot() { return getRobotTurnRateDeg() <= autoShootMaxTurnDegPerSec; }

    /** TeleOp auto shoot waits until the robot is under both limits; autos skip this check. */
    public boolean isSlowEnoughToAutoShoot() {
        return autonomousAiming || (isMovingSlowEnoughToAutoShoot() && isTurningSlowEnoughToAutoShoot());
    }

    private double allianceTurretOffsetDeg() {
        return aim.getAlliance() == Alliance.BLUE ? blueTurretOffsetDeg : 0;
    }

    /** Adds autoPreloadTurretOffsetDeg to the aim while on (auto preload; Three Tip's start-side shots too). */
    public void setPreloadAimOffset(boolean on) { preloadAimOffset = on; }

    private double preloadTurretOffsetDeg() {
        if (!preloadAimOffset) return 0;
        return autoPreloadTurretOffsetDeg
                + (threeTipShots == ThreeTipShots.PRELOAD ? threeTipPreloadExtraTurretDeg : 0);
    }

    /** Three Tip turns on its offsets (PRELOAD from start, LATER once the preload is done). init() resets it. */
    public void setThreeTipShots(ThreeTipShots shots) { threeTipShots = shots; }

    /** RPM the auto adds to the table: Three Tip's offset when on, else the preload's while that's on. */
    private double autoRpmOffset() {
        switch (threeTipShots) {
            case PRELOAD: return threeTipPreloadRpmOffset;
            case LATER: return preloadAimOffset ? threeTipShotRpmOffset : 0; // start-side shots only
            default: return preloadAimOffset ? autoPreloadRpmOffset : 0;
        }
    }

    private boolean hasValidAutomaticShot() {
        return trackingEnabled && flywheelEnabled && shooter.getTargetRPM() > 0
                && (!zoneRequired || aim.isInZone()) && aim.getCell() == targetCell;
    }

    /** Update shot commands before Intake decides whether to feed this loop. */
    public void updateShooting(int ballCount) {
        lastBallCount = ballCount;
        if (!trackingEnabled) return;

        aim.update(pose.get(), velocity.get());
        double distance = aim.getDistance();
        double rpm = shooterData.getRPMVal(distance);
        double hood = shooterData.getAngleVal(distance);
        boolean valid = rpm != shooterData.INVALID && hood != shooterData.INVALID;
        shooter.setTargetRPM(flywheelEnabled && valid ? Math.max(0, rpm + rpmOffset + autoRpmOffset()) : 0);
        shooter.updateShotSpeedReadiness(rpmTolerance);
        if (flywheelEnabled && valid) {
            double wantedHood = hood + hoodOffset;
            if (Double.isNaN(lastHood) || Math.abs(wantedHood - lastHood) > HOOD_DEADBAND) {
                shooter.setHoodPos(wantedHood);
                lastHood = wantedHood;
            }
        }
        TurretAim.Cell aimCell = aim.getCell();
        if (lastAimCell != null && aimCell != lastAimCell) cellSwingActive = true;
        lastAimCell = aimCell;
        double turretAngle = aim.getTurretAngle()
                + Math.toRadians(turretOffsetDeg + innateTurretOffset + allianceTurretOffsetDeg()
                        + preloadTurretOffsetDeg());
        if (!autonomousAiming && (cellSwingActive || aim.isInCellSwitchBand())) {
            turret.aimAt(turretAngle, cellSwitchTurretVel);
        } else {
            turret.aimAt(turretAngle);
        }
        // Not isTurretAtTarget: while tracking, the target moves a little every loop
        if (cellSwingActive && turret.getRemainingMoveDeg() <= 2) cellSwingActive = false;

        // An active batch keeps feeding during empty confirmation so a ball can cross the unsensed slot.
        boolean canFeed = ballCount > 0 || (automaticFiring && confirmingEmpty);
        if (automaticRequest == AutomaticFireRequest.NONE || !canFeed || !hasValidAutomaticShot()) {
            automaticFiring = false;
        } else if (!automaticFiring && isReadyForRequestedSpeed() && turret.isTurretNearTarget(fireTurretToleranceDeg())
                && isSlowEnoughToAutoShoot()) {
            // RPM normally dips during feeding. Check it again only when starting another dump.
            automaticFiring = true;
        }
        if (!manualRequested || !flywheelEnabled || shooter.getTargetRPM() <= 0) {
            manualFiring = false;
        } else if (isAtShotSpeed() && isTurretReadyForManual()) {
            manualFiring = true; // Only the start is checked; like a dump, it then fires until Y is let go
        }

        lights.setLights(Lights.colorForBallCount(ballCount));
    }


    /**
     * Logs each ball that leaves (see ShotDetector) under Shot/..., on the loop it's found. Shot/Count steps up
     * by one per shot, so each step in the log is a ball. A burst is one firing (an auto shoot dump or one
     * manual Y hold). Watches while firing and for shotTailMs after, for balls already on their way.
     */
    private void trackShots() {
        long now = System.nanoTime();
        boolean firing = isFiring();
        if (firing && !wasFiring) {
            burstStartNs = now;
            burstShots = 0;
        }
        wasFiring = firing;
        if (firing) lastFiringNs = now;

        double target = shooter.getTargetRPM();
        if (target <= 0) {
            shotDetector.reset();
            return;
        }
        if (!shooter.hasNewRPMSample()) return;

        boolean watching = firing || (lastFiringNs != 0 && now - lastFiringNs <= (long) (shotTailMs * 1_000_000.0));
        double exitRPM = shotDetector.addSample(now, shooter.getCurrentRPM(), watching);
        if (Double.isNaN(exitRPM)) return;

        shotCount++;
        burstShots++;
        Logger.recordOutput("Shot/Count", shotCount);
        Logger.recordOutput("Shot/BurstShot", burstShots); // 1 = first ball of this firing
        Logger.recordOutput("Shot/ExitRPM", exitRPM);
        Logger.recordOutput("Shot/TargetRPM", target);
        Logger.recordOutput("Shot/ExitErrorRPM", exitRPM - target);
        Logger.recordOutput("Shot/Hood", shooter.getHoodPos());
        Logger.recordOutput("Shot/DistanceIn", aim.getDistance());
        Logger.recordOutput("Shot/BallsLeft", lastBallCount); // the filtered count lags a few loops
        Logger.recordOutput("Shot/Manual", manualFiring);
        Logger.recordOutput("Shot/MsSinceFireStart", (now - burstStartNs) / 1e6);
        Logger.recordOutput("Shot/MsSincePrevShot", burstShots > 1 ? (now - lastShotNs) / 1e6 : -1);
        lastShotNs = now;
    }

    //---------------- Interface Methods ----------------
    @Override
    public void init(){
        lastHood = Double.NaN;
        preloadAimOffset = false;
        threeTipShots = ThreeTipShots.OFF;
        shooter.init();
        turret.init();
        lights.init();
    }

    @Override
    public void logPsiKitData() {
        Logger.recordOutput("Outtake/AutoFiring", automaticFiring);
        Logger.recordOutput("Outtake/ManualFiring", manualFiring);
        Logger.recordOutput("Outtake/TurretNearTarget", turret.isTurretNearTarget(fireTurretToleranceDeg()));
        // Where the aim math thinks the shot should go (inches, field frame), to check misses against
        Logger.recordOutput("Aim/Cell", String.valueOf(aim.getCell()));
        Logger.recordOutput("Aim/TargetX", aim.getTargetX());
        Logger.recordOutput("Aim/TargetY", aim.getTargetY());
        Logger.recordOutput("Aim/AimX", aim.getAimX());
        Logger.recordOutput("Aim/AimY", aim.getAimY());
        Logger.recordOutput("Aim/TurretX", aim.getTurretX());
        Logger.recordOutput("Aim/TurretY", aim.getTurretY());
        Logger.recordOutput("Aim/DistanceIn", aim.getDistance());
        Logger.recordOutput("Aim/TurretAngleDeg", Math.toDegrees(aim.getTurretAngle()));
        Logger.recordOutput("Aim/TurretOffsetDeg", turretOffsetDeg);
        Logger.recordOutput("Aim/AllianceOffsetDeg", allianceTurretOffsetDeg());
        Logger.recordOutput("Aim/InnateOffsetDeg", innateTurretOffset);
        Logger.recordOutput("Aim/PreloadOffsetDeg", preloadTurretOffsetDeg());
        Logger.recordOutput("Shooter/PreloadRpmOffset", preloadAimOffset ? autoPreloadRpmOffset : 0);
        Logger.recordOutput("Shooter/AutoRpmOffset", autoRpmOffset()); // the one actually applied
        Logger.recordOutput("Auto/ThreeTipShots", threeTipShots.name());
        Logger.recordOutput("Aim/CellSwitchSlow", !autonomousAiming && (cellSwingActive || aim.isInCellSwitchBand()));
        turret.logPsiKitData();
    }

    @Override
    public void update(){
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Outtake/Shooter")) {
            shooter.update();
            trackShots();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Outtake/Turret")) {
            turret.update();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Outtake/Lights")) {
            lights.update();
        }
    }

    @Override
    public void stop(){
        try {
            stopShooting();
        } finally {
            lights.stop();
        }
    }

}
