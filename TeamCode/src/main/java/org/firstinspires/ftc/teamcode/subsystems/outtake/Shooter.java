package org.firstinspires.ftc.teamcode.subsystems.outtake;

import com.arcrobotics.ftclib.controller.PIDFController;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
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
    private final LynxModule flywheelHub; // Whose bulk read time the RPM uses; null = BulkReadClock's first hub
    private final Servo hood;
    private final HardwareMap.DeviceMapping<VoltageSensor> voltageSensors;

    //---------------- Software ----------------
    private final Utility util = new Utility();
    private final double hoodStart = 0.76;

    private double flywheelPow = 0.0;
    // Each setPower() is its own hub command (~1-2 ms), so skip power changes smaller than this. With
    // p = 0.005, 0.02 lets the speed drift ~4 RPM before the next write (~8 at the old p 0.0025). 0.01 until 2026-12-06, when RPM
    // noise moved the power ~0.05 per sample and almost nothing was skipped; with the RPM sliding window,
    // 0.02 skipped ~55% of writes offline. A change to 0 is always written.
    public static double flywheelWriteThreshold = 0.02;
    private double lastWrittenPow = Double.NaN;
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
    // changes slowly, so read it twice a second instead of on every PID update, and from one hub only (both
    // hubs are on the same battery). The Control Hub's sensor is read first: it doesn't go over RS485.
    public static double voltageRefreshMs = 500.0;
    // Compensation only follows the battery's slow level (see batteryCompensation)
    public static double compMinVolts = 12.0, compMaxVolts = 14.0;
    public static double voltageWindowMs = 5000.0;
    private final java.util.ArrayDeque<double[]> recentVoltages = new java.util.ArrayDeque<>(); // {timeNs, volts}
    private final java.util.List<VoltageSensor> voltageSensorOrder = new java.util.ArrayList<>();
    private double cachedBatteryVoltage = Double.NaN;
    private long lastVoltageReadNs = 0;

    public static double TICKS_PER_REV = 4000.0; // ELC Encoder V2 (4000 CPR)
    public static double SHOOTER_GEAR_RATIO = 1.0;
    public static double encoderSign = 1.0; // Flips decreasing ticks to positive outward RPM
    public static double minSampleMs = 15.0; // Was 25; shorter now that the read time comes from the bulk read
    // Sliding window: each new sample's RPM spans about rpmWindowMs (from the stored point whose age is closest
    // to it), not only the newest interval, and still updates on every new sample. Why: most of the sample-to-sample
    // RPM noise is timing, not real speed. The recorded read time is a fraction of a ms off from when the hub
    // latched the encoder, and 0.3 ms over a 17 ms interval is ~50 RPM. Over a longer span the same error is a
    // smaller share. 2026-12-06 Shooting Loop Time Test (FAST loops, holding ~2200 RPM): one ~17 ms interval
    // ±38 RPM sd, ~50 ms ±17, and the reading follows a falling dip ~18 ms later (dips take ~120 ms to fall).
    // Time-based so it's about the same at any loop time: 3 intervals (~51 ms) in ~17 ms fast loops, 2 (48-56 ms)
    // in TeleOp's ~24-28 ms loops. (Until 2026-12-08 it took the newest point at least this old, so a 24 ms loop
    // used 3 intervals, ~72 ms.)
    // 0 = newest interval only (the old way).
    public static double rpmWindowMs = 50.0;
    private static final int RPM_HISTORY = 16; // Enough for 50 ms even if minSampleMs is set low
    private final int[] samplePos = new int[RPM_HISTORY]; // Ring buffer of sample points
    private final long[] sampleTimeNs = new long[RPM_HISTORY];
    private int sampleCount = 0;
    private int newestSample = 0;
    private boolean hasLastReading = false;
    private boolean lastTimeFromBulkClock = false;
    private boolean newSampleThisUpdate = false;

    private final PIDFController flywheelPID;
    // p 0.005 since 2026-12-09 (was 0.0025): during a 4-ball burst the wheel sat 100-140 RPM low for ~350 ms
    // while the PID only asked for 0.75-0.8 power, and the later balls fell short. At 0.005 a 100 RPM drop asks
    // for ~full power. f is right (steady power ≈ f × target, ~0.48 at 2104). Untried on the robot: watch the
    // steady wobble and the overshoot after a burst in the rlog.
    public static double p = 0.005, i = 0.0, d = 0.0, f = 0.000228;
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
    // Off since 2026-12-08: with p 0.0025 the PID only asks for more than 0.8 when ~130+ RPM low, so the cap
    // only trimmed ~0.05 for a loop or two at the bottom of a dip. Recoveries in the 12-06/12-08 rlogs averaged
    // 0.67 power, and the ~+20 RPM overshoot happens at 0.5-0.6 power, under the cap. Recovery is slow because
    // of the weak p and the ball loading the wheel for up to ~200 ms, not the cap.
    public static boolean nearTargetCapEnabled = false;
    public static double nearTargetBandRPM = 150;
    public static double nearTargetMaxPower = 0.8;
    private boolean nearTargetCapActive = false;
    // Fire-start boost (off by default, untried): from fireBoostDelayMs to fireBoostDelayMs + fireBoostMs (ms)
    // after firing starts, power is at least fireBoostPower (0-1, max(PID, boost), clamped to the max power).
    // Why: in a 4-ball burst ball 2 flies lowest. The balls touch, so ball 2 reaches the wheel ~100-110 ms
    // after ball 1 (at firePower 0.75 or 0.55) while the wheel is still slowed by ball 1. A boost triggered by
    // the RPM drop is too late: the drop shows 45-75 ms after ball 1 hits (50 ms RPM window). So this is timed
    // from fire start instead (ball 1 reaches the wheel roughly ~90 ms after it). Outtake reports fire start
    // (noteFireStart). Timed only from fire start, so it runs out even if firing stops early (balls already
    // fed still reach the wheel). Applied every loop, after the PID and the near-target cap, so it starts on
    // time between RPM samples; the PID keeps running underneath so its state stays current.
    public static boolean fireBoostEnabled = false;
    public static double fireBoostDelayMs = 50;
    public static double fireBoostMs = 200;
    public static double fireBoostPower = 1.0;
    private long fireStartNs = 0; // System.nanoTime() when firing last started; 0 = none since the last stop
    private boolean fireBoostActive = false;
    private double appliedPow = 0.0; // what update() last sent to the motor (flywheelPow, or the boost above it)
    private final ElapsedTime shotSettleTimer = new ElapsedTime();
    private boolean insideShotSpeedWindow;
    private boolean useFlywheelPID = true;

    public static double flywheelTargetRPM = 0;
    private double currentRPM = 0;
    private double flywheelMaxPower = 1.0;

    private double flywheelOffset = 0;
    private double hoodOffset = 0;
    private double newRPM = flywheelTargetRPM + flywheelOffset;
    private double lastCompensation = 1.0; // batteryCompensation() as last applied, for the log


    // Diagnostic heartbeat counter
    private int updateCount = 0;


    //---------------- Constructor ----------------
    public Shooter(HardwareMap map) {
        voltageSensors = map.voltageSensor;
        orderVoltageSensors(map);
        flywheel = map.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        hood = map.get(Servo.class, "hood");
        flywheelHub = findHub(map, flywheel);

        BulkReadClock.reset(); // Forget a previous OpMode's bulk read time

        flywheelPID = new PIDFController(p, i, d, f);
        stop();
        flywheelPID.setIntegrationBounds(-integrationBounds, integrationBounds);
        flywheelPID.setTolerance(posTolerance);
    }

    //---------------- Core Methods ----------------
    private void setFlywheel(double pow){
        boolean firstWrite = Double.isNaN(lastWrittenPow);
        boolean toZero = pow == 0 && lastWrittenPow != 0;
        if (!firstWrite && !toZero && Math.abs(pow - lastWrittenPow) < flywheelWriteThreshold) return;
        flywheel.setPower(pow);
        lastWrittenPow = pow;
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
        newSampleThisUpdate = takeRPMSample();
        return newSampleThisUpdate;
    }

    private boolean takeRPMSample() {
        long beforeReadNs = System.nanoTime();
        int currentPos = flywheel.getCurrentPosition();
        long afterReadNs = System.nanoTime();

        // With MANUAL bulk caching the position came from this hub's bulk read at the start of the loop, so
        // use the time right before that read (see BulkReadClock). Otherwise getCurrentPosition() just read
        // the hub, so use the middle of that read.
        long bulkReadNs = BulkReadClock.getReadTimeNs(flywheelHub);
        boolean fromBulkClock = bulkReadNs != 0;
        long currentTimeNs = fromBulkClock ? bulkReadNs : beforeReadNs + (afterReadNs - beforeReadNs) / 2;

        // The two clocks can have different zeros, so start a new window if the source changed.
        if (!hasLastReading || fromBulkClock != lastTimeFromBulkClock) {
            sampleCount = 0;
            storeSample(currentPos, currentTimeNs);
            lastTimeFromBulkClock = fromBulkClock;
            hasLastReading = true;
            return false;
        }

        long elapsedNs = currentTimeNs - sampleTimeNs[newestSample];
        if (elapsedNs <= 0 || elapsedNs < (long) (minSampleMs * 1_000_000.0)) return false;
        storeSample(currentPos, currentTimeNs);

        // Measure from the earlier point whose age is closest to rpmWindowMs (a tie goes to the newer one), or
        // the oldest one kept (right after a reset, or if the history doesn't reach back that far). Points
        // older than the first one past the window are only further off, so stop there.
        long windowNs = (long) (rpmWindowMs * 1_000_000.0);
        int from = (newestSample - 1 + samplePos.length) % samplePos.length;
        long bestDiffNs = Long.MAX_VALUE;
        for (int back = 1; back < sampleCount; back++) {
            int idx = (newestSample - back + samplePos.length) % samplePos.length;
            long ageNs = currentTimeNs - sampleTimeNs[idx];
            long diffNs = Math.abs(ageNs - windowNs);
            if (diffNs < bestDiffNs) {
                bestDiffNs = diffNs;
                from = idx;
            }
            if (ageNs >= windowNs) break;
        }
        double deltaTicks = (currentPos - samplePos[from]) * encoderSign;
        double deltaSeconds = (currentTimeNs - sampleTimeNs[from]) / 1_000_000_000.0;
        currentRPM = velToRPM(deltaTicks / deltaSeconds);
        return true;
    }

    private void storeSample(int pos, long timeNs) {
        newestSample = (newestSample + 1) % samplePos.length;
        samplePos[newestSample] = pos;
        sampleTimeNs[newestSample] = timeNs;
        sampleCount = Math.min(sampleCount + 1, samplePos.length);
    }

    public double setFlywheelPID(double targetRPM) {
        // Only run the PID on a new speed sample. Between samples the RPM is held, so the D term would
        // see zero change for a few loops and then one big jump (a spike in power). Hold the power instead.
        if (!updateMeasuredRPM()) return flywheelPow;

        flywheelPID.setPIDF(p, i, d, f);
        double requestedPower = flywheelPID.calculate(currentRPM, targetRPM); // Always run, keeps PID state current

        recoveryBoostActive = recoveryBoostEnabled && targetRPM - currentRPM > recoveryBandRPM;
        lastCompensation = batteryCompensation();
        double pidPower = util.clamp(requestedPower * lastCompensation, 0, flywheelMaxPower);
        // Never less than the PID asks for: on spin-up from 0 the PID wants full power, so keep that
        flywheelPow = recoveryBoostActive
                ? Math.max(pidPower, Math.min(recoveryBoostPower, flywheelMaxPower))
                : pidPower;

        nearTargetCapActive = nearTargetCapEnabled && Math.abs(targetRPM - currentRPM) <= nearTargetBandRPM;
        if (nearTargetCapActive) flywheelPow = Math.min(flywheelPow, nearTargetMaxPower);
        return flywheelPow;
    }

    /**
     * NOMINAL_VOLTAGE / battery level, for a normal battery's slow 12-14 V range only. The level is the
     * highest reading of the last voltageWindowMs, clamped to compMinVolts-compMaxVolts, so a reading taken
     * during a momentary dip (motors starting) doesn't add power for the next 500 ms: the PID handles dips.
     * Never more than 1.0 (no boost below 12 V); 0.857 at 14 V.
     */
    private double batteryCompensation() {
        long nowNs = System.nanoTime();
        if (Double.isNaN(cachedBatteryVoltage) || nowNs - lastVoltageReadNs >= (long) (voltageRefreshMs * 1_000_000.0)) {
            double reading = readBatteryVoltage();
            lastVoltageReadNs = nowNs;
            if (Double.isFinite(reading)) recentVoltages.addLast(new double[]{nowNs, reading});
            while (!recentVoltages.isEmpty()
                    && nowNs - (long) recentVoltages.peekFirst()[0] > (long) (voltageWindowMs * 1_000_000.0)) {
                recentVoltages.removeFirst();
            }
            double highest = Double.NaN;
            for (double[] sample : recentVoltages) {
                if (Double.isNaN(highest) || sample[1] > highest) highest = sample[1];
            }
            cachedBatteryVoltage = Double.isNaN(highest) ? Double.POSITIVE_INFINITY : highest;
        }
        if (!Double.isFinite(cachedBatteryVoltage)) return 1.0;
        return NOMINAL_VOLTAGE / util.clamp(cachedBatteryVoltage, compMinVolts, compMaxVolts);
    }

    /** The first valid voltage, Control Hub first (one hub command normally), or +infinity if none read. */
    private double readBatteryVoltage() {
        // Sensors added to the map after construction (tests) aren't in the ordered list
        Iterable<VoltageSensor> sensors = voltageSensorOrder.isEmpty() ? voltageSensors : voltageSensorOrder;
        for (VoltageSensor sensor : sensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0 && Double.isFinite(voltage)) return voltage;
        }
        return Double.POSITIVE_INFINITY;
    }

    /** The hub the motor is plugged into (a motor controller and its hub report the same connection info). */
    private static LynxModule findHub(HardwareMap map, DcMotorEx motor) {
        try {
            String motorConnection = motor.getController().getConnectionInfo();
            for (LynxModule hub : map.getAll(LynxModule.class)) {
                if (hub.getConnectionInfo().equals(motorConnection)) return hub;
            }
        } catch (RuntimeException e) {
            // Mocked hardware in tests: fall back to BulkReadClock's first hub
        }
        return null;
    }

    /** Voltage sensors with the Control Hub's first (it's registered under the hub's name). */
    private void orderVoltageSensors(HardwareMap map) {
        voltageSensorOrder.clear();
        for (LynxModule hub : map.getAll(LynxModule.class)) {
            if (!hub.isParent()) continue;
            for (String name : map.getNamesOf(hub)) {
                for (java.util.Map.Entry<String, VoltageSensor> entry : voltageSensors.entrySet()) {
                    if (entry.getKey().equals(name)) voltageSensorOrder.add(entry.getValue());
                }
            }
        }
        for (VoltageSensor sensor : voltageSensors) {
            if (!voltageSensorOrder.contains(sensor)) voltageSensorOrder.add(sensor);
        }
    }

    public void setFlywheelRPM(double target){
        setFlywheelPow(setFlywheelPID(target));
    }

    public double getCurrentRPM(){
        return currentRPM;
    }

    /** Whether the last update() measured a new RPM (it holds the old one between samples). */
    public boolean hasNewRPMSample() {
        return newSampleThisUpdate;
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

    /** Power sent to the motor: the PID's (or set) power, or the fire-start boost while it's active. */
    public double getCurrentPower(){
        return fireBoostActive ? appliedPow : flywheelPow;
    }

    /**
     * Outtake calls this on the loop firing starts (rising edge of isFiring), with System.nanoTime(). Only
     * stores the time; update() decides whether the fire-start boost is on. A new firing restarts the timer.
     */
    public void noteFireStart(long nowNs) {
        fireStartNs = nowNs;
    }

    /** Whether the fire-start boost window (fireBoostDelayMs .. + fireBoostMs after fire start) covers now. */
    private boolean isInFireBoostWindow(long nowNs) {
        if (!fireBoostEnabled || fireStartNs == 0) return false;
        double sinceStartMs = (nowNs - fireStartNs) / 1_000_000.0;
        return sinceStartMs >= fireBoostDelayMs && sinceStartMs < fireBoostDelayMs + fireBoostMs;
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
        recentVoltages.clear();
        recoveryBoostActive = false;
        nearTargetCapActive = false;
        fireStartNs = 0;
        fireBoostActive = false;
        appliedPow = 0;
        hoodChanged = false;
        insideShotSpeedWindow = false;
        flywheelPID.reset();
        flywheel.setPower(0);
        lastWrittenPow = 0;
    }

    @Override
    public void logPsiKitData() {

    }

    @Override
    public void update(){
        updateCount++;
        newSampleThisUpdate = false;
        newRPM = flywheelTargetRPM + flywheelOffset;

        fireBoostActive = false;
        if (useFlywheelPID) {
            if (newRPM <= 0) {
                flywheelPID.reset();
                flywheelPow = 0;
                recoveryBoostActive = false;
                nearTargetCapActive = false;
                fireStartNs = 0; // a later spin-up must not boost from an old firing
                updateMeasuredRPM();
            } else {
                setFlywheelRPM(newRPM);
                fireBoostActive = isInFireBoostWindow(System.nanoTime());
            }
        }

        // flywheelPow stays the PID's own output (held between samples), so the boost ends cleanly when its
        // window does instead of being held until the next RPM sample
        appliedPow = fireBoostActive
                ? Math.max(flywheelPow, Math.min(fireBoostPower, flywheelMaxPower))
                : flywheelPow;
        setFlywheel(appliedPow);

        // Every loop, so logs show each sample and what power it caused (telemetry only logs ~4/s)
        Logger.recordOutput("Shooter/RPM", currentRPM);
        Logger.recordOutput("Shooter/Power", appliedPow);
        Logger.recordOutput("Shooter/RecoveryBoost", recoveryBoostActive);
        Logger.recordOutput("Shooter/NearTargetCap", nearTargetCapActive);
        Logger.recordOutput("Shooter/FireBoost", fireBoostActive);
        // Setpoints and battery every loop, so each shot's settings are in the log (StreamMan reads them to
        // compare shots): the target the PID chased, the hood position, and the battery level and the
        // compensation factor applied to power. No hardware reads: the voltage is the cached one (refreshed
        // every voltageRefreshMs); PsiKit stores a value only when it changes.
        Logger.recordOutput("Shooter/TargetRPM", newRPM);
        Logger.recordOutput("Shooter/HoodPos", hoodPos);
        Logger.recordOutput("Shooter/BatteryV", Double.isFinite(cachedBatteryVoltage) ? cachedBatteryVoltage : Double.NaN);
        Logger.recordOutput("Shooter/VoltageComp", lastCompensation);

        if (hoodChanged){
            setHood(hoodPos);
            hoodChanged = false;
        }
    }
}
