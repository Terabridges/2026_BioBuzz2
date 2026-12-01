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
import org.firstinspires.ftc.teamcode.utility.Utility;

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

    public static double TICKS_PER_REV = 4000.0; // ELC Encoder V2 (4000 CPR)
    public static double SHOOTER_GEAR_RATIO = 1.0;
    public static double encoderSign = 1.0; // Flips decreasing ticks to positive outward RPM

    // Low-Pass Filter Alpha (0.8 = 80% new data, 20% history)
    public static double rpmSmoothing = 0.2;

    // Voltage Feedforward Constants
    public static double kS = 1.13;       // Volts to overcome static friction
    public static double kV = 0.0000345;  // Volts per Tick-Per-Second (tuned for 4000 CPR)

    // Feedback Constants (Keep I and D at 0)
    public static double kP = 0.0000;
    public static double kI = 0.0;
    public static double kD = 0.0;

    private final PIDFController flywheelPID;
    public static double p = 0.000, i = 0.0, d = 0.00000, f = 0; //old f = 0.000227
    public static double integrationBounds = 200;
    public static double posTolerance = 100;
    public static double shotSettleTimeMs = 150.0;
    private final ElapsedTime shotSettleTimer = new ElapsedTime();
    private boolean insideShotSpeedWindow;
    private boolean useFlywheelPID = true;

    public static double flywheelTargetRPM = 0;
    public static double filterTolerance = 25;
    private double currentRPM = 0;
    public double measuredRPM = 0;
    private double flywheelMaxPower = 1.0;

    private double flywheelOffset = 0;
    private double hoodOffset = 0;
    private double newRPM = flywheelTargetRPM + flywheelOffset;
    private double lastPos = 0;
    public long lastTimeNs = System.nanoTime();

    // Diagnostic heartbeat counter
    private int updateCount = 0;
    public long currentTimeNs = 0;
    // Median Filter Variables
    private double[] rpmHistory = new double[5];
    private int historyIndex = 0;
    private double historySum = 0;
    private boolean arrayFilled = false;

    //---------------- Constructor ----------------
    public Shooter(HardwareMap map) {
        voltageSensors = map.voltageSensor;
        flywheel = map.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        hood = map.get(Servo.class, "hood");

        // The 'f' term in FTCLib's PIDFController is set to 0.0 because
        // we are manually calculating our custom kS and kV voltage Feedforward.
        flywheelPID = new PIDFController(kP, kI, kD, 0.0);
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

    public void hoodUp(){ setHoodPos(hoodPos + hoodStep); }
    public void hoodDown(){ setHoodPos(hoodPos - hoodStep); }
    public double getHoodPos(){ return hoodPos; }

    public boolean isShooting(){ return flywheelTargetRPM > 0; }

    public void toggleShooting(){
        setTargetRPM(isShooting() ? 0 : shootRPM);
    }

    public void adjustShootRPM(double delta){
        shootRPM = util.clamp(shootRPM + delta, 0, maxRPM);
        if (isShooting()) {
            setTargetRPM(shootRPM);
        }
    }

    public void increaseShootRPM(){ adjustShootRPM(rpmStep); }
    public void decreaseShootRPM(){ adjustShootRPM(-rpmStep); }
    public double getShootRPM(){ return shootRPM; }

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

    public void updateCacheTimestamp(long nanoTime) {
        this.currentTimeNs = nanoTime;
    }

    private double getPositionRPM() {
        double currentPos = flywheel.getCurrentPosition() * encoderSign;
        long currentNs = this.currentTimeNs != 0 ? this.currentTimeNs : System.nanoTime();

        if (currentNs <= lastTimeNs) {
            lastTimeNs = currentNs;
            return currentRPM;
        }

        double deltaPos = currentPos - lastPos;
        double deltaTimeSec = (currentNs - lastTimeNs) / 1e9;

        lastPos = currentPos;
        lastTimeNs = currentNs;

        double rawTPS = deltaPos / deltaTimeSec;
        double rawRPM = velToRPM(rawTPS);
        measuredRPM = rawRPM;

// --- 5-Point Moving Average Filter ---
// 1. Subtract the oldest RPM value from our running total
        historySum -= rpmHistory[historyIndex];

// 2. Add the brand new raw RPM to the array and the running total
        rpmHistory[historyIndex] = rawRPM;
        historySum += rawRPM;

// 3. Move the index forward
        historyIndex++;
        if (historyIndex >= 5) {
            historyIndex = 0;
            arrayFilled = true;
        }

// 4. Calculate the average. (Prevent dividing by 5 on the first few loops before the array is full)
        if (arrayFilled) {
            currentRPM = historySum / 5.0;
        } else {
            currentRPM = historySum / (historyIndex == 0 ? 5 : historyIndex);
        }

        return currentRPM;
    }

    public double setFlywheelPID(double targetRPM) {
        // Update gains in case they were changed in FTC Dashboard
        // 'f' is kept so your OpModes/Dashboard don't break.
        flywheelPID.setPIDF(p, i, d, f);

        currentRPM = getPositionRPM();

        // 1. PID(F) power based on FTCLib's calculation
        double pidPower = flywheelPID.calculate(currentRPM, targetRPM);

        // 2. Voltage Compensation
        double voltage = getLiveVoltage();
        if (voltage <= 0 || !Double.isFinite(voltage)) {
            voltage = 12.0; // Fallback
        }

        // Scale the base PID(F) power using original logic
        pidPower *= (12.0 / voltage);

        // 3. Calculate Custom Feedforward (kS and kV) in Volts
        double targetTPS = RPMToVel(targetRPM);
        double customFfVolts = 0.0;

        // Only apply feedforward if we are actually trying to shoot
        if (targetRPM > 0) {
            customFfVolts = kS + (kV * targetTPS);
        }

        // 4. Convert the custom feedforward volts into a motor power percentage
        // by dividing it by our current live voltage.
        double customFfPower = customFfVolts / voltage;

        // Combine the components
        double totalPower = pidPower + customFfPower;

        flywheelPow = util.clamp(totalPower, 0, flywheelMaxPower);
        return flywheelPow;
    }

    private double getLiveVoltage() {
        double batteryVoltage = 12.0; // Fallback
        for (VoltageSensor sensor : voltageSensors) {
            double voltage = sensor.getVoltage();
            if (voltage > 0 && Double.isFinite(voltage)) {
                batteryVoltage = Math.min(batteryVoltage, voltage);
            }
        }
        return batteryVoltage;
    }

    public void setFlywheelRPM(double target){
        setFlywheelPow(setFlywheelPID(target));
    }

    public double getCurrentRPM(){ return currentRPM; }
    public double getMeasuredRPM() { return measuredRPM; }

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

//    public void setTargetRPM(double rpm){ flywheelTargetRPM = rpm; }
    public void setTargetRPM(double rpm) {
        // If the target changes drastically, kill the filter lag instantly
        if (Math.abs(flywheelTargetRPM - rpm) > filterTolerance) {
            currentRPM = measuredRPM;
        }
        flywheelTargetRPM = rpm;
    }
    public double getTargetRPM(){ return flywheelTargetRPM + flywheelOffset; }
    public double getCurrentPower(){ return flywheelPow; }
    public int getUpdateCount() { return updateCount; }

    public double getCurrentPosition() {
        return flywheel.getCurrentPosition() * encoderSign;
    }

    public boolean getUseFlywheel(){ return useFlywheelPID; }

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
        hoodChanged = false;
        insideShotSpeedWindow = false;
        flywheelPID.reset();
        flywheel.setPower(0);
        lastPos = getCurrentPosition();
        lastTimeNs = System.nanoTime();
    }

    @Override
    public void logPsiKitData() {}

    @Override
    public void update(){
        updateCount++;
        newRPM = flywheelTargetRPM + flywheelOffset;

        if (useFlywheelPID) {
            if (newRPM <= 0) {
                flywheelPID.reset();
                flywheelPow = 0;
                // Keep filter updated while coasting to a stop
                currentRPM = getPositionRPM();
            } else {
                setFlywheelRPM(newRPM);
            }
        } else {
            currentRPM = getPositionRPM();
        }

        setFlywheel(flywheelPow);

        if (hoodChanged){
            setHood(hoodPos);
            hoodChanged = false;
        }
    }
}