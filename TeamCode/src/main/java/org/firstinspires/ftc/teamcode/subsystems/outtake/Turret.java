package org.firstinspires.ftc.teamcode.subsystems.outtake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.utility.AbsoluteAnalogEncoder;
import org.firstinspires.ftc.teamcode.utility.Utility;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.psilynx.psikit.core.Logger;

@Configurable
public class Turret implements Subsystem {

    //---------------- Hardware ----------------
    private Servo turretLeft;
    private Servo turretRight;
    private AnalogInput turretAnalog;
    private AbsoluteAnalogEncoder turretEnc;
    private Utility util;

    //---------------- Software ----------------
    private final double rightTurretOffset = -0.008;
    private boolean negativeOffset;

    private final double turretPwmMinUs = 500; // are these the right limits?
    private final double turretPwmMaxUs = 2500;
    // Servo 0-1 is the servo's whole turn, so its position sensor wraps right past both ends (the encoder
    // wraps at about -0.004 and 1.021). If the turret is carried past the wrap (2026-12-05 12:05 rlog: at
    // 0.98 during a fast clockwise robot turn), the servo thinks it is at the other end, drives the wrong way
    // and stalls until pushed back by hand. Both servos stay this far inside the ends. 0.04-0.96 is still
    // ~440 deg of turret, more than a full turn, so every direction stays reachable.
    private final double turretEndMargin = 0.04;
    private final double turretMinPos = turretEndMargin;
    private final double turretMaxPos = 1 - turretEndMargin;
    private final double turretStartPos = 0.5;

    double dt;
    double maxStep;
    double error;


    private final double turretDefaultVel = 1.0; // servo units per second, 1.0 = full travel in 1 sec (480 deg/s)
    private final double turretManualVel = 0.3; // positive = counterclockwise (left)

    private final double turretRangeDeg = 480;
    private final double turretStartAngleDeg = 180;
    private final double turretDirection = 1;
    private final double fullTurnPos = 360 / turretRangeDeg;

    //---------------- Encoder (turret_left_analog) ----------------
    // Real turret position from a servo's feedback wire: volts = encOffsetV + encVoltsPerPos * position, where
    // position is the left servo's (the turret position everything else uses). The whole 0-1 range is one sweep
    // of the encoder (no rollover), so one reading gives the turret angle.
    // Since 2026-12-08 "turret_left_analog" is the RIGHT servo's wire, on Control Hub analog 0 (moved off the
    // Expansion Hub). The right servo sits 0.008 below the left and its sensor reads a bit differently, so with
    // the old left-servo offset (0.0121) the turret read ~6 deg off at rest and autos never fired (2.5 deg
    // tolerance). Offset refit from the 2026-12-08 19:28 TeleOp and 19:46/19:47 auto rlogs at rest (left 0.43-0.78),
    // slope kept from the 2026-12-04 fit: within ~1.1 deg of the command. Refit if a servo or the wire changes.
    // Aim check (isTurretNearTarget) uses the commanded position only by default (2026-12-08). The encoder
    // reads 4-17 deg off while the flywheel spins up or the spinner/transfer run (motor current shifts the
    // analog reading; seen on both servos' wires and both hubs), which blocked or delayed shots. What it added
    // was small: the servo trails the command by 70-100 ms but a ball takes 170-400 ms from feed start to
    // leaving, and the tolerances already pass the ~3 deg stop-short. It is still read and logged every loop
    // (Turret/RealPos, RealErrorDeg). true = also require the encoder to be on target when it reads.
    public static boolean aimUsesEncoder = false;
    public static double encOffsetV = -0.0288; // 0.0121 with the left servo's wire (2026-12-04)
    public static double encVoltsPerPos = 3.2202;
    // Readings outside this window are skipped: 0 V means no wire, and a few glitch samples read up to 3.46 V.
    // The reachable range (0.008-1) is 0.04-3.23 V.
    private final double encMinValidV = 0.02;
    private final double encMaxValidV = 3.35;
    // No good reading for this long: fall back to the commanded position so auto shoot isn't stuck
    private final double encTimeoutMs = 250;

    private final double[] realSamples = new double[3]; // median of the last 3 removes single-sample jumps
    private int realSampleCount = 0;
    private int realSampleIndex = 0;
    private double realPos = turretStartPos;
    private double encVolts = 0;
    private final ElapsedTime sinceGoodRead = new ElapsedTime();

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double turretCurrentPos = turretStartPos;
    // Each servo write is its own hub command: writing both turret servos every loop while tracking cost
    // ~2.6 ms per loop (2026-12-04 rlogs). So a write that would move the turret less than this is skipped
    // (1 deg = 0.002 servo = ~4 us of PWM, about what the servos resolve; auto shoot allows 9 deg).
    // turretCurrentPos still steps every loop, so while it moves the servos can be up to this far behind it.
    private final double writeDeadbandDeg = 1.0;
    // Once the command has stayed within settleToleranceDeg for settleLoops loops, write it exactly once,
    // so a stopped turret doesn't sit up to writeDeadbandDeg off its aim.
    private final double settleToleranceDeg = 0.05;
    private final int settleLoops = 3;
    private double stillAnchorPos = Double.NaN;
    private int stillLoopCount = 0;
    private boolean settleWritten = false;
    private double lastWrittenPos = Double.NaN;
    private double turretTargetPos = turretStartPos;
    private double turretVel = turretDefaultVel;

    //---------------- Constructor ----------------
    public Turret(HardwareMap map) {
        turretLeft = map.get(Servo.class, "turret_left");
        turretRight = map.get(Servo.class, "turret_right");
        turretAnalog = map.get(AnalogInput.class, "turret_left_analog");
        turretEnc = new AbsoluteAnalogEncoder(turretAnalog, 3.3, 0, 1);
        util = new Utility();
        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(turretPwmMinUs, turretPwmMaxUs);
        ((PwmControl) turretLeft).setPwmRange(pwmRange);
        ((PwmControl) turretRight).setPwmRange(pwmRange);

        negativeOffset = rightTurretOffset < 0;
    }

    //---------------- Core Methods ----------------
    private double clampTurret(double pos){
        return util.clamp(pos, (negativeOffset ? turretMinPos-rightTurretOffset : turretMinPos), (negativeOffset ? turretMaxPos : turretMaxPos-rightTurretOffset));
    }

    private void writeTurret(double pos){
        writeTurret(pos, false);
    }

    private void writeTurret(double pos, boolean force){
        turretCurrentPos = clampTurret(pos);

        // How many loops the command has stayed in one spot (measured from where it stopped, so a slow creep
        // still counts as moving)
        if (!Double.isNaN(stillAnchorPos)
                && Math.abs(turretCurrentPos - stillAnchorPos) * turretRangeDeg < settleToleranceDeg) {
            stillLoopCount++;
        } else {
            stillAnchorPos = turretCurrentPos;
            stillLoopCount = 0;
            settleWritten = false;
        }

        if (!force && !Double.isNaN(lastWrittenPos)) {
            boolean bigEnough = Math.abs(turretCurrentPos - lastWrittenPos) * turretRangeDeg >= writeDeadbandDeg;
            boolean settle = stillLoopCount >= settleLoops && !settleWritten
                    && turretCurrentPos != lastWrittenPos;
            if (!bigEnough && !settle) return;
        }
        settleWritten = stillLoopCount >= settleLoops;
        turretLeft.setPosition(turretCurrentPos);
        turretRight.setPosition(turretCurrentPos+rightTurretOffset);
        lastWrittenPos = turretCurrentPos;
    }

    //---------------- Methods ----------------
    public void moveTurret(double pos, double vel){
        turretTargetPos = clampTurret(pos);
        turretVel = Math.abs(vel);
    }

    public void moveTurret(double pos){
        moveTurret(pos, turretDefaultVel);
    }

    public void setTurretVel(double vel){
        if (vel == 0){
            turretTargetPos = turretCurrentPos;
        } else {
            moveTurret(vel > 0 ? turretMaxPos : turretMinPos, vel);
        }
    }

    public void turnTurretLeft(){
        setTurretVel(turretManualVel);
    }

    public void turnTurretRight(){
        setTurretVel(-turretManualVel);
    }

    public void stopTurret(){
        setTurretVel(0);
    }

    public void aimAt(double angleRad){
        moveTurret(positionFor(angleRad, turretCurrentPos));
    }

    /** Like aimAt, at vel servo units per second (1.0 = 480 deg/s, the default). */
    public void aimAt(double angleRad, double vel){
        moveTurret(positionFor(angleRad, turretCurrentPos), vel);
    }

    public double positionFor(double angleRad, double fromPos){
        double fromStartDeg = Math.toDegrees(TurretAim.wrapAngle(angleRad - Math.toRadians(turretStartAngleDeg)));
        double base = turretStartPos + turretDirection * fromStartDeg / turretRangeDeg;

        double best = Double.NaN;
        for (double pos : new double[]{base - fullTurnPos, base, base + fullTurnPos}) {
            if (clampTurret(pos) != pos) continue; // out of range
            if (Double.isNaN(best) || Math.abs(pos - fromPos) < Math.abs(best - fromPos)) best = pos;
        }
        return Double.isNaN(best) ? clampTurret(base) : best;
    }

    /** The commanded (rate-limited) position. It runs ~60-80 ms ahead of the real turret. */
    public double getTurretPos(){return turretCurrentPos;}

    /** True when the encoder gave a good reading in the last encTimeoutMs. */
    public boolean isEncoderOk(){
        return realSampleCount > 0 && sinceGoodRead.milliseconds() <= encTimeoutMs;
    }

    /** Measured turret position (servo units) from the encoder, or the commanded position if it isn't working. */
    public double getRealTurretPos(){
        return isEncoderOk() ? realPos : turretCurrentPos;
    }

    public double getTurretTargetPos(){return turretTargetPos;}

    /** How far the commanded position still has to go to reach the target, degrees. */
    public double getRemainingMoveDeg(){
        return Math.abs(turretTargetPos - turretCurrentPos) * turretRangeDeg;
    }

    public boolean isTurretAtTarget(){
        return turretCurrentPos == turretTargetPos;
    }

    /**
     * Commanded position within tolDeg turret degrees of the target. With aimUsesEncoder and a working
     * encoder the real turret must be too (its position is from the last update(), one loop old).
     */
    public boolean isTurretNearTarget(double tolDeg){
        boolean commandNear = Math.abs(turretTargetPos - turretCurrentPos) * turretRangeDeg <= tolDeg;
        if (!commandNear || !aimUsesEncoder || !isEncoderOk()) return commandNear;
        return Math.abs(turretTargetPos - realPos) * turretRangeDeg <= tolDeg;
    }

    /**
     * Real (encoder) turret within tolDeg of the target, for checks that need the turret actually there (the
     * auto Hive checks); falls back to the commanded check when the encoder isn't reading.
     */
    public boolean isRealTurretNearTarget(double tolDeg) {
        if (!isEncoderOk()) return isTurretNearTarget(tolDeg);
        return Math.abs(turretTargetPos - realPos) * turretRangeDeg <= tolDeg;
    }

    public double getRightTurretOffset(){return rightTurretOffset;}

    //---------------- Interface Methods ----------------
    /**
     * Commanded vs real turret, to check whether the servos keep up with turretDefaultVel (added 2026-12-01).
     * Positions are servo units (0-1, 480 turret deg). The encoder reads the left servo's shaft: 0-360 servo deg
     * per turn, with an offset and direction that aren't calibrated, so compare how it moves, not its value.
     * With MANUAL bulk caching the analog read comes from the loop's bulk read.
     */
    @Override
    public void logPsiKitData() {
        Logger.recordOutput("Turret/TargetPos", turretTargetPos);
        Logger.recordOutput("Turret/CommandPos", turretCurrentPos);
        Logger.recordOutput("Turret/CommandLagDeg", (turretTargetPos - turretCurrentPos) * turretRangeDeg);
        Logger.recordOutput("Turret/EncoderVolts", encVolts);
        Logger.recordOutput("Turret/EncoderOk", isEncoderOk());
        Logger.recordOutput("Turret/RealPos", realPos);
        Logger.recordOutput("Turret/RealErrorDeg", (turretTargetPos - realPos) * turretRangeDeg);
    }

    private void readEncoder(){
        double v;
        try {
            v = turretEnc.getVoltage();
        } catch (RuntimeException e) {
            return; // No analog hardware behind it (unit tests): counts as no reading
        }
        encVolts = v;
        if (v < encMinValidV || v > encMaxValidV) return;
        if (sinceGoodRead.milliseconds() > encTimeoutMs) clearRealSamples(); // don't mix in readings from before a dropout
        realSamples[realSampleIndex] = (v - encOffsetV) / encVoltsPerPos;
        realSampleIndex = (realSampleIndex + 1) % realSamples.length;
        if (realSampleCount < realSamples.length) realSampleCount++;
        realPos = median(realSamples, realSampleCount);
        sinceGoodRead.reset();
    }

    private void clearRealSamples(){
        realSampleCount = 0;
        realSampleIndex = 0;
    }

    private static double median(double[] values, int count){
        if (count == 1) return values[0];
        if (count == 2) return (values[0] + values[1]) / 2;
        double a = values[0], b = values[1], c = values[2];
        return Math.max(Math.min(a, b), Math.min(Math.max(a, b), c));
    }

    @Override
    public void stop(){
        stopTurret();
    }

    @Override
    public void init(){
        turretTargetPos = turretStartPos;
        writeTurret(turretStartPos, true);
        clearRealSamples(); // old readings are from before the move to the start position
        loopTimer.reset();
    }

    @Override
    public void update(){
        readEncoder();

        dt = loopTimer.seconds();
        loopTimer.reset();

        if (!isTurretAtTarget()){
            maxStep = turretVel * dt;
            error = turretTargetPos - turretCurrentPos;
            writeTurret(Math.abs(error) <= maxStep ? turretTargetPos : turretCurrentPos + Math.signum(error) * maxStep);
        } else {
            writeTurret(turretCurrentPos); // Holding still: lets the settle write land the servos exactly on it
        }
    }

}
