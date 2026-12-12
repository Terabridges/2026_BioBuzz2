package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.subsystems.outtake.Turret;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;

/**
 * Checks where the turret physically points at servo position 0.5.
 *
 * Commands the turret straight to 0.5 plus a hand offset: no aim, no shot offsets, no encoder correction. (The
 * left servo gets exactly the commanded position; the right servo keeps Turret's built-in -0.008 pair offset so
 * the two servos don't fight each other.)
 *
 * Gamepad 1:
 *   B                   back to 0.5 (offset cleared)
 *   D-pad left / right  offset one degree counterclockwise / clockwise (same direction as Main TeleOp)
 *
 * Nothing moves during Init. At Start the turret goes to 0.5.
 */
@Configurable
@TeleOp(name = "Turret Center Check", group = "Test")
public class TurretCenterCheck extends OpMode {

    //---------------- Tunable (Panels) ----------------
    public static double offsetStepDeg = 1;

    //---------------- Constants ----------------
    private static final double CENTER_POS = 0.5;
    private static final double TURRET_RANGE_DEG = 480; // turret degrees per 1.0 of servo travel
    private static final double ANALOG_MAX_V = 3.3;

    //---------------- Hardware ----------------
    private Turret turret;
    private AnalogInput turretAnalog;

    //---------------- Software ----------------
    private JoinedTelemetry joinedTelemetry;
    private double offsetDeg = 0; // positive = counterclockwise (left)
    private final EdgeDetector bButton = new EdgeDetector(this::center);
    private final EdgeDetector leftButton = new EdgeDetector(() -> setOffset(offsetDeg + offsetStepDeg));
    private final EdgeDetector rightButton = new EdgeDetector(() -> setOffset(offsetDeg - offsetStepDeg));

    //---------------- OpMode ----------------
    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        turretAnalog = hardwareMap.get(AnalogInput.class, "turret_left_analog");
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void init_loop() {
        joinedTelemetry.addLine("Turret Center Check: press Start. The turret goes to 0.5.");
        addEncoderTelemetry();
        joinedTelemetry.update();
    }

    @Override
    public void start() {
        turret.init(); // writes 0.5 straight away
        offsetDeg = 0;
    }

    @Override
    public void loop() {
        bButton.update(gamepad1.b);
        leftButton.update(gamepad1.dpad_left);
        rightButton.update(gamepad1.dpad_right);

        turret.update();

        joinedTelemetry.addData("Offset", "%+.1f deg", offsetDeg);
        joinedTelemetry.addData("Commanded (left servo)", "%.4f (target %.4f)",
                turret.getTurretPos(), turret.getTurretTargetPos());
        addEncoderTelemetry();
        joinedTelemetry.addLine("B: back to 0.5. D-pad left/right: offset 1 deg.");
        joinedTelemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
    }

    //---------------- Helpers ----------------
    private void center() {
        setOffset(0);
    }

    private void setOffset(double deg) {
        offsetDeg = deg;
        turret.moveTurret(CENTER_POS + offsetDeg / TURRET_RANGE_DEG);
    }

    private void addEncoderTelemetry() {
        double volts = turretAnalog.getVoltage();
        joinedTelemetry.addData("Encoder raw", "%.4f V  (%.4f of 3.3 V)", volts, volts / ANALOG_MAX_V);
    }
}
