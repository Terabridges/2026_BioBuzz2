package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.utility.DigitalModeCache;
import org.firstinspires.ftc.teamcode.utility.intakeUtility.RealTimeBallFilter;

@Configurable
public class Spinner implements Subsystem {

    //---------------- Hardware ----------------
    private DigitalChannel sensor1; // Entry sensor
    private DigitalChannel sensor3;
    private DigitalChannel sensor4; // Exit/Outtake sensor
    private DcMotorEx spinner;

    //---------------- Software ----------------
    public static final int MAX_BALLS = 3;
    private int ballCount = 0;
    private double spinnerPow = 0.0;
    private boolean allBeamsBlocked;

    // --- EDGE DETECTION VARIABLES ---
    private boolean previousSensor1State = false;
    private boolean newBallDetectedThisLoop = false;

    public static double beam1HoldSeconds = 0.25;

    private final ElapsedTime sensor1Timer = new ElapsedTime();
    private final ElapsedTime sensor4Timer = new ElapsedTime();
    private final ElapsedTime sensor1HoldTimer = new ElapsedTime();

    //---------------- Constructor ----------------
    public Spinner(HardwareMap map) {
        sensor1 = map.get(DigitalChannel.class, "distance_1");
        sensor3 = map.get(DigitalChannel.class, "distance_3");
        sensor4 = map.get(DigitalChannel.class, "distance_4");

        sensor1.setMode(DigitalChannel.Mode.INPUT);
        sensor3.setMode(DigitalChannel.Mode.INPUT);
        sensor4.setMode(DigitalChannel.Mode.INPUT);
        DigitalModeCache.apply(map);

        spinner = map.get(DcMotorEx.class, "spinner");
        spinner.setDirection(DcMotorSimple.Direction.REVERSE);
        spinner.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    //---------------- Core Methods ----------------
    private void setSpinner(double pow) {
        spinner.setPower(pow);
    }

    public void setSpinnerPow(double pow) { spinnerPow = pow; }
    public void setSpinnerSpinIn() { spinnerPow = 0.98; }
    public void setSpinnerSpinOut() { spinnerPow = -0.98; }
    public void setSpinnerSpinIn(double pow) { spinnerPow = Math.abs(pow); }
    public void setSpinnerSpinOut(double pow) { spinnerPow = -Math.abs(pow); }
    public void setSpinnerSpinZero() { spinnerPow = 0.0; }

    public boolean isSensor1Broken() { return sensor1.getState(); }
    public boolean isSensor2Broken() { return false; }
    public boolean isSensor3Broken() { return sensor3.getState(); }
    public boolean isSensor4Broken() { return sensor4.getState(); }

    public int getBallCount() { return ballCount; }
    public void setBallCount(int count) { this.ballCount = Math.max(0, Math.min(MAX_BALLS, count)); }
    public void incrementCount() { setBallCount(this.ballCount + 1); }
    public boolean isFull() { return ballCount >= MAX_BALLS; }
    public boolean areAllBeamsBlocked() { return allBeamsBlocked; }

    /**
     * Used by TrackingControl to wait until a new ball enters the intake.
     * Returns true only on the exact loop cycle the beam is first broken.
     */
    public boolean sensorDetectsNewBall() {
        return newBallDetectedThisLoop;
    }

    public void initBallCount() {
        allBeamsBlocked = false;
        previousSensor1State = false;
        newBallDetectedThisLoop = false;
        sensor1Timer.reset();
        sensor4Timer.reset();
        sensor1HoldTimer.reset();
    }

    public static int countBlockedBeams(boolean s1, boolean s3, boolean s4) {
        return (s1 ? 1 : 0) + (s3 ? 1 : 0) + (s4 ? 1 : 0);
    }

    private final RealTimeBallFilter ballFilter = new RealTimeBallFilter();

    public void updateBallCount() {
        boolean beam1 = isSensor1Broken();

        // 1. Edge Detection Logic for TrackingControl
        // If the beam is broken now, but wasn't broken last loop, we have a new ball entering
        newBallDetectedThisLoop = (beam1 && !previousSensor1State);
        previousSensor1State = beam1;

        // 2. Existing Hold Logic
        if (!beam1) sensor1HoldTimer.reset();
        boolean s1 = beam1 && sensor1HoldTimer.seconds() >= beam1HoldSeconds;
        boolean s3 = isSensor3Broken();
        boolean s4 = isSensor4Broken();

        allBeamsBlocked = s1 && s3 && s4;

        // You can choose to rely entirely on incrementCount() from TrackingControl,
        // or keep this filter running in the background for manual overrides.
        ballCount = ballFilter.update(countBlockedBeams(s1, s3, s4));
    }

    //---------------- Interface Methods ----------------
    @Override
    public void init() {
        stop();
        initBallCount();
    }

    @Override
    public void stop() {
        spinnerPow = 0;
        setSpinner(0);
    }

    @Override
    public void update() {
        setSpinner(spinnerPow);
        updateBallCount();
    }
}