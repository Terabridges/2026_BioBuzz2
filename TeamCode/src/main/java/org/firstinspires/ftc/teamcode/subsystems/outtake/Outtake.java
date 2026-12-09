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
    public static double autoShootMaxSpeedInPerSec = 10;
    private static final double HOOD_DEADBAND = 0.002;
    private enum AutomaticFireRequest { NONE, AT_SPEED, AT_SETTLED_SPEED, WITHOUT_SPEED_CHECK }

    private final ShooterData shooterData = new ShooterData();
    private final TurretAim aim = new TurretAim(Alliance.RED);
    private Supplier<Pose> pose;
    private Supplier<Velocity> velocity;
    private TurretAim.Cell targetCell = TurretAim.Cell.CLOSE;
    private boolean trackingEnabled;
    private boolean zoneRequired = true; // TeleOp; autonomous turns it off (setZoneRequired)
    private boolean autonomousAiming; // set by setAutonomousAiming
    private boolean flywheelEnabled;
    private AutomaticFireRequest automaticRequest = AutomaticFireRequest.NONE;
    private boolean manualRequested;
    private boolean automaticFiring;
    private boolean manualFiring;
    private double rpmOffset;
    private double hoodOffset;
    private double turretOffsetDeg;
    private double lastHood = Double.NaN;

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

    /** Preload fallback still checks for balls, a valid target Cell, and turret alignment. */
    public void requestFireWithoutSpeedCheck() { automaticRequest = AutomaticFireRequest.WITHOUT_SPEED_CHECK; }

    public void stopFiring() {
        automaticRequest = AutomaticFireRequest.NONE;
        automaticFiring = false;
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

    /** Whether the turret (real position when the encoder works) is close enough for a manual shot to start. */
    public boolean isTurretReadyForManual() { return turret.isTurretNearTarget(manualTurretToleranceDeg); }

    public boolean isReadyToFire() {
        return hasValidAutomaticShot()
                && isAtShotSpeed() && turret.isTurretNearTarget(fireTurretToleranceDeg());
    }

    private boolean isReadyForRequestedSpeed() {
        switch (automaticRequest) {
            case AT_SPEED: return isAtShotSpeed();
            case AT_SETTLED_SPEED: return shooter.isShotSpeedSettled();
            case WITHOUT_SPEED_CHECK: return true;
            default: return false;
        }
    }

    /** Robot speed in inches/s from the motion source, or 0 without one. */
    public double getRobotSpeed() {
        Velocity v = velocity == null ? null : velocity.get();
        return v == null ? 0 : Math.hypot(v.vx, v.vy);
    }

    /** TeleOp auto shoot waits until the robot is under autoShootMaxSpeedInPerSec; autos skip this check. */
    public boolean isSlowEnoughToAutoShoot() {
        return autonomousAiming || getRobotSpeed() <= autoShootMaxSpeedInPerSec;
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
        shooter.setTargetRPM(flywheelEnabled && valid ? Math.max(0, rpm + rpmOffset) : 0);
        shooter.updateShotSpeedReadiness(rpmTolerance);
        if (flywheelEnabled && valid) {
            double wantedHood = hood + hoodOffset;
            if (Double.isNaN(lastHood) || Math.abs(wantedHood - lastHood) > HOOD_DEADBAND) {
                shooter.setHoodPos(wantedHood);
                lastHood = wantedHood;
            }
        }
        turret.aimAt(aim.getTurretAngle() + Math.toRadians(turretOffsetDeg));

        // RPM normally dips during feeding. Check it again only when starting another dump.
        if (automaticRequest == AutomaticFireRequest.NONE || ballCount < 1 || !hasValidAutomaticShot()) {
            automaticFiring = false;
        } else if (!automaticFiring && isReadyForRequestedSpeed() && turret.isTurretNearTarget(fireTurretToleranceDeg())
                && isSlowEnoughToAutoShoot()) {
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
