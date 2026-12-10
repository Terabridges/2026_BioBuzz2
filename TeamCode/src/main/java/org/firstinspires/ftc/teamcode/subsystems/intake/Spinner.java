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
//    private DigitalChannel sensor2; // distance_2 removed from the robot
    private DigitalChannel sensor3;
    private DigitalChannel sensor4; // Exit/Outtake sensor
    private DcMotorEx spinner;

    //---------------- Software ----------------
    // Ivy holds 4 balls in slots 4 (shooter end) to 1 (intake end), filled in that order. Slot 2 has had no
    // sensor since distance_2 broke (2026-12-08), so the count is blocked beams, not balls: 3 = all beams
    // blocked = 4 balls (full). A ball in slot 2 isn't seen, so 2 and 3 balls both read 2.
    public static final int MAX_BALLS = 3;
    private int ballCount = 0;
    private double spinnerPow = 0.0;
    private boolean allBeamsBlocked;
    // Beam 1 counts only once it has stayed blocked this long. The 3rd ball rolling past beam 1 on its way to
    // slot 2 blocks it for 30-150 ms; a 4th ball sitting there blocks it for 0.5 s or more (2026-12-09 TeleOp
    // rlogs). Without the hold, a pass could win the 7-sample vote and flash the light green, and the Flower
    // pickup (which stops the intake when all beams read blocked) could stop it mid-pass.
    public static double beam1HoldSeconds = 0.25;

    private final ElapsedTime sensor1Timer = new ElapsedTime();
    private final ElapsedTime sensor4Timer = new ElapsedTime();
    private final ElapsedTime sensor1HoldTimer = new ElapsedTime();

    //---------------- Constructor ----------------
    public Spinner(HardwareMap map) {
        sensor1 = map.get(DigitalChannel.class, "distance_1");
//        sensor2 = map.get(DigitalChannel.class, "distance_2");
        sensor3 = map.get(DigitalChannel.class, "distance_3");
        sensor4 = map.get(DigitalChannel.class, "distance_4");

        sensor1.setMode(DigitalChannel.Mode.INPUT);
//        sensor2.setMode(DigitalChannel.Mode.INPUT);
        sensor3.setMode(DigitalChannel.Mode.INPUT);
        sensor4.setMode(DigitalChannel.Mode.INPUT);
        // The SDK re-asks the hub for each pin's mode every 500 ms (~2 ms per sensor); see DigitalModeCache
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

    //---------------- Methods ----------------
    public void setSpinnerPow(double pow) { spinnerPow = pow; }
    public void setSpinnerSpinIn() { spinnerPow = 0.98; }
    public void setSpinnerSpinOut() { spinnerPow = -0.98; }
    public void setSpinnerSpinIn(double pow) { spinnerPow = Math.abs(pow); }
    public void setSpinnerSpinOut(double pow) { spinnerPow = -Math.abs(pow); }
    public void setSpinnerSpinZero() { spinnerPow = 0.0; }

    public boolean isSensor1Broken() { return sensor1.getState(); }
//    public boolean isSensor2Broken() { return sensor2.getState(); }
    public boolean isSensor2Broken() { return false; } // distance_2 removed: always reads clear
    public boolean isSensor3Broken() { return sensor3.getState(); }
    public boolean isSensor4Broken() { return sensor4.getState(); }

    public int getBallCount() { return ballCount; }
    /** Power last requested (written in update()). */
    public double getSpinnerPow() { return spinnerPow; }
    public void setBallCount(int count) { this.ballCount = Math.max(0, Math.min(MAX_BALLS, count)); }
    public boolean isFull() { return ballCount >= MAX_BALLS; }
    public boolean areAllBeamsBlocked() { return allBeamsBlocked; }

    public void initBallCount() {
        allBeamsBlocked = false;
        sensor1Timer.reset();
        sensor4Timer.reset();
        sensor1HoldTimer.reset();
    }

    /**
     * One ball per blocked beam (1, 3, 4). With distance_2 gone, beams 3 and 4 are separate ball slots, so the
     * old "two neighbouring beams = one straddling ball while spinning" rule read a full robot (4 balls, 3 beams)
     * as 2 whenever the spinner ran, and the light dropped from green (2026-12-09).
     */
    public static int countBlockedBeams(boolean s1, boolean s3, boolean s4) {
        return (s1 ? 1 : 0) + (s3 ? 1 : 0) + (s4 ? 1 : 0);
    }

    private final RealTimeBallFilter ballFilter = new RealTimeBallFilter();
    public void updateBallCount() {
        boolean beam1 = isSensor1Broken();
        if (!beam1) sensor1HoldTimer.reset();
        boolean s1 = beam1 && sensor1HoldTimer.seconds() >= beam1HoldSeconds;
        boolean s3 = isSensor3Broken();
        boolean s4 = isSensor4Broken();
        allBeamsBlocked = s1 && s3 && s4;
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
