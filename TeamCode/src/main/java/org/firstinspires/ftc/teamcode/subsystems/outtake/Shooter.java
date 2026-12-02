package org.firstinspires.ftc.teamcode.subsystems.outtake;

import com.arcrobotics.ftclib.controller.PIDFController;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.utility.BulkReadClock;
import org.firstinspires.ftc.teamcode.utility.Utility;
import org.psilynx.psikit.core.Logger;

@Configurable
public class Shooter implements Subsystem {

    //---------------- Hardware ----------------
    private final DcMotorEx flywheel;
    private final Servo hood;
    private final HardwareMap.DeviceMapping<VoltageSensor> voltageSensors;

    //---------------- Software ----------------
    private final Utility util = new Utility();
    private final double hoodStart = 0.76;

    private double flywheelPow = 0.0;
    private double hoodPos = hoodStart;
    private boolean hoodChanged = false;
    private final double hoodMin = 0.39;
    private final double hoodMax = 0.82;
    public static double hoodStep = 0.02;

    public static double shootRPM = 2000;
    public static double rpmStep = 100;
    private final double maxRPM = 6000;
    private static final double NOMINAL_VOLTAGE = 12.0;
    // Each hub's getVoltage() is its own hub command (not in the bulk read), ~2-4 ms each. Battery voltage
    // changes slowly, so read it a few times a second instead of on every PID update.
    public static double voltageRefreshMs = 250.0;
    private double cachedBatteryVoltage = Double.NaN;
    private long lastVoltageReadNs = 0;

    public static double TICKS_PER_REV = 4000.0; // ELC Encoder V2 (4000 CPR)
    public static double SHOOTER_GEAR_RATIO = 1.0;
    public static double encoderSign = 1.0; // Flips decreasing ticks to positive outward RPM
    public static double minSampleMs = 15.0; // Was 25; shorter now that the read time comes from the bulk read
    private int lastPos = 0;
    private long lastTimeNs = 0;
    private boolean hasLastReading = false;
    private boolean lastTimeFromBulkClock = false;

    private final PIDFController flywheelPID;
    public static double p = 0.0025, i = 0.0, d = 0.0, f = 0.000228;
    public static double integrationBounds = 200;
    public static double posTolerance = 120;
    public static double shotSettleTimeMs = 150.0;
    // Recovery boost: when a ball pulls the RPM more than recoveryBandRPM below target, use full power
    // instead of the PID. P alone pushes weakly once the error gets small, so the last part of the
    // recovery was slow (dips of ~150-190 RPM took 200-300 ms in the 2026-11-29 logs).
    public static boolean recoveryBoostEnabled = false; // Off since 2026-12-01 (user)
    public static double recoveryBandRPM = 60;
    // Full power overshot ~75-90 RPM after 4-ball dumps (2026-11-29), which can send the last ball long.
    // 0.85 after that, then 0.75, 0.8 since 2026-12-01.
    public static double recoveryBoostPower = 0.8;
    private boolean recoveryBoostActive = false;
    // Near-target cap: within nearTargetBandRPM of the target (either side), power can't go above
    // nearTargetMaxPower. Applied last, so it also limits the recovery boost inside the band.
    public static boolean nearTargetCapEnabled = true;
    public static double nearTargetBandRPM = 150;
    public static double nearTargetMaxPower = 0.8;
    private boolean nearTargetCapActive = false;
    private final ElapsedTime shotSettleTimer = new ElapsedTime();
    private boolean insideShotSpeedWindow;
    private boolean useFlywheelPID = true;

    public static double flywheelTargetRPM = 0;
    private double currentRPM = 0;
    private double flywheelMaxPower = 1.0;

    private double flywheelOffset = 0;
    private double hoodOffset = 0;
    private double newRPM = flywheelTargetRPM + flywheelOffset;


    // Diagnostic heartbeat counter
    private int updateCount = 0;


    //---------------- Constructor ----------------
    public Shooter(HardwareMap map) {
        voltageSensors = map.voltageSensor;
        flywheel = map.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        hood = map.get(Servo.class, "hood");

        BulkReadClock.reset(); // Forget a previous OpMode's bulk read time

        flywheelPID = new PIDFController(p, i, d, f);
        stop();
        flywheelPID.setIntegrationBounds(-integrationBounds, integrationBounds);
        flywheelPID.setTolerance(posTolerance);
    }

    //---------------- Core Methods ----------------
    private void setFlywheel(double pow){
        flywheel.setPower(pow);
    }

    private void setHood(double pos){
        hood.setPosition(util.clamp(pos, hoodMin, hoodMax));
    }


    //---------------- Methods ----------------
    public void setFlywheelPow(double pow){
        flywheelPow = pow;
    }

    public void setHoodPos(double pos){
        hoodChanged = true;
        hoodPos = util.clamp(pos, hoodMin, hoodMax);
    }

    public void hoodUp(){
        setHoodPos(hoodPos + hoodStep);
    }

    public void hoodDown(){
        setHoodPos(hoodPos - hoodStep);
    }

    public double getHoodPos(){return hoodPos;}

    public boolean isShooting(){
        return flywheelTargetRPM > 0;
    }

    public void toggleShooting(){
        setTargetRPM(isShooting() ? 0 : shootRPM);
    }

    public void adjustShootRPM(double delta){
        shootRPM = util.clamp(shootRPM + delta, 0, maxRPM);
        if (isShooting()) {
            setTargetRPM(shootRPM);
        }
    }

    public void increaseShootRPM(){
        adjustShootRPM(rpmStep);
    }

    public void decreaseShootRPM(){
        adjustShootRPM(-rpmStep);
    }

    public double getShootRPM(){return shootRPM;}

    public double getFlywheelVel() {
        return RPMToVel(currentRPM);
    }

    public double velToRPM(double tps) {
        double rps = tps / (TICKS_PER_REV * SHOOTER_GEAR_RATIO);
        return rps * 60;
    }

    public double RPMToVel(double rpm) {
        double tpm = rpm * TICKS_PER_REV * SHOOTER_GEAR_RATIO;
        return tpm / 60;
    }

    /**
     * Updates currentRPM from the change in encoder position over at least minSampleMs.
     * Returns true only on loops that got a new speed sample.
     */
    private boolean updateMeasuredRPM() {
        long beforeReadNs = System.nanoTime();
        int currentPos = flywheel.getCurrentPosition();
        long afterReadNs = System.nanoTime();

        // With MANUAL bulk caching the position came from the bulk read at the start of the loop, so use
        // that read's time. Otherwise getCurrentPosition() just read the hub, so use the middle of that read.
        long bulkReadNs = BulkReadClock.getReadTimeNs();
        boolean fromBulkClock = bulkReadNs != 0;
        long currentTimeNs = fromBulkClock ? bulkReadNs : beforeReadNs + (afterReadNs - beforeReadNs) / 2;

        // The two clocks can have different zeros, so start a new window if the source changed.
        if (!hasLastReading || fromBulkClock != lastTimeFromBulkClock) {
            lastPos = currentPos;
            lastTimeNs = currentTimeNs;
            lastTimeFromBulkClock = fromBulkClock;
            hasLastReading = true;
            return false;
        }

        long elapsedNs = currentTimeNs - lastTimeNs;
        if (elapsedNs < (long) (minSampleMs * 1_000_000.0)) return false;

        double deltaTicks = (currentPos - lastPos) * encoderSign;
        double deltaSeconds = elapsedNs / 1_000_000_000.0;
        currentRPM = velToRPM(deltaTicks / deltaSeconds);

        lastPos = currentPos;
        lastTimeNs = currentTimeNs;
        return true;
    }

    public double setFlywheelPID(double targetRPM) {
        // Only run the PID on a new speed sample. Between samples the RPM is held, so the D term would
        // see zero change for a few loops and then one big jump (a spike in power). Hold the power instead.
        if (!updateMeasuredRPM()) return flywheelPow;

        flywheelPID.setPIDF(p, i, d, f);
        double requestedPower = flywheelPID.calculate(currentRPM, targetRPM); // Always run, keeps PID state current

        recoveryBoostActive = recoveryBoostEnabled && targetRPM - currentRPM > recoveryBandRPM;
        double pidPower = util.clamp(requestedPower * batteryCompensation(), 0, flywheelMaxPower);
        // Never less than the PID asks for: on spin-up from 0 the PID wants full power, so keep that
        flywheelPow = recoveryBoostActive
                ? Math.max(pidPower, Math.min(recoveryBoostPower, flywheelMaxPower))
                : pidPower;

        nearTargetCapActive = nearTargetCapEnabled && Math.abs(targetRPM - currentRPM) <= nearTargetBandRPM;
        if (nearTargetCapActive) flywheelPow = Math.min(flywheelPow, nearTargetMaxPower);
        return flywheelPow;
    }

    private double batteryCompensation() {
        long nowNs = System.nanoTime();
        if (Double.isNaN(cachedBatteryVoltage) || nowNs - lastVoltageReadNs >= (long) (voltageRefreshMs * 1_000_000.0)) {
            cachedBatteryVoltage = readBatteryVoltage();
            lastVoltageReadNs = nowNs;
        }
        return Double.isFinite(cachedBatteryVoltage) ? NOMINAL_VOLTAGE / cachedBatteryVoltage : 1.0;
    }

    /** Lowest valid voltage across the hubs, or +infinity if none read. */
    private double readBatteryVoltage() {
        double batteryVoltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0 && Double.isFinite(voltage)) batteryVoltage = Math.min(batteryVoltage, voltage);
        }
        return batteryVoltage;
    }

    public void setFlywheelRPM(double target){
        setFlywheelPow(setFlywheelPID(target));
    }

    public double getCurrentRPM(){
        return currentRPM;
    }

    // True when the flywheel is on and within tolerance (RPM) of its target
    public boolean isAtRPM(double tolerance){
        return isShooting() && Math.abs(getTargetRPM() - currentRPM) <= tolerance;
    }

    public void updateShotSpeedReadiness(double tolerance) {
        boolean insideWindow = isAtRPM(tolerance);
        if (insideWindow && !insideShotSpeedWindow) shotSettleTimer.reset();
        insideShotSpeedWindow = insideWindow;
    }

    public boolean isShotSpeedSettled() {
        return insideShotSpeedWindow && shotSettleTimer.milliseconds() >= shotSettleTimeMs;
    }

    public void setTargetRPM(double rpm){
        flywheelTargetRPM = rpm;
    }

    public double getTargetRPM(){
        return flywheelTargetRPM + flywheelOffset;
    }

    public double getCurrentPower(){
        return flywheelPow;
    }

    public int getUpdateCount() {
        return updateCount;
    }

    public double getCurrentPosition() {
        return flywheel.getCurrentPosition() * encoderSign;
    }

    public boolean getUseFlywheel(){return useFlywheelPID;}

    public void toggleUseFlywheel(){
        useFlywheelPID = !useFlywheelPID;
        flywheelPID.reset();
        if (!useFlywheelPID) {
            flywheelPow = 0;
        }
    }

    //---------------- Interface Methods ----------------
    @Override
    public void init(){
        stop();
        setHoodPos(hoodStart);
    }

    @Override
    public void stop(){
        flywheelTargetRPM = 0;
        flywheelOffset = 0;
        newRPM = 0;
        flywheelPow = 0;
        hasLastReading = false;
        cachedBatteryVoltage = Double.NaN; // Read fresh on the next spin-up
        recoveryBoostActive = false;
        nearTargetCapActive = false;
        hoodChanged = false;
        insideShotSpeedWindow = false;
        flywheelPID.reset();
        flywheel.setPower(0);
    }

    @Override
    public void logPsiKitData() {

    }

    @Override
    public void update(){
        updateCount++;
        newRPM = flywheelTargetRPM + flywheelOffset;

        if (useFlywheelPID) {
            if (newRPM <= 0) {
                flywheelPID.reset();
                flywheelPow = 0;
                recoveryBoostActive = false;
                nearTargetCapActive = false;
                updateMeasuredRPM();
            } else {
                setFlywheelRPM(newRPM);
            }
        }

        setFlywheel(flywheelPow);

        // Every loop, so logs show each sample and what power it caused (telemetry only logs ~4/s)
        Logger.recordOutput("Shooter/RPM", currentRPM);
        Logger.recordOutput("Shooter/Power", flywheelPow);
        Logger.recordOutput("Shooter/RecoveryBoost", recoveryBoostActive);
        Logger.recordOutput("Shooter/NearTargetCap", nearTargetCapActive);

        if (hoodChanged){
            setHood(hoodPos);
            hoodChanged = false;
        }
    }
}
