package org.firstinspires.ftc.teamcode.control.drive;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.Control;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.utility.driveUtility.Rates;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;

/** MainTeleOp's drive mappings and stick processing, for either drivetrain backend. */
@Configurable
public class DriveControl implements Control {
    public static double maxRate = 1.0;
    public static double moveCenterRate = 0.7;
    public static double moveExpo = 0.4;
    public static double deadzone = 0.01;
    public static double turnCenterRate = 0.375;
    public static double turnExpo = 0.4;
    // Full turn stick gives this much turn power (2026-12-01, user: cap turning at 0.8)
    public static double maxTurn = 0.8;
    // Turn multiplier in slow mode. 1.0 = turning stays the same speed in slow mode (user, 2026-12-01)
    public static double slowTurnScale = 1.0;

    private final Drive drive;
    protected final Gamepad gamepad;
    private final boolean ratesEnabled;
    private boolean fieldCentric;
    // The blue driver stands rotated 180 deg from the red driver, so field-centric "forward" points the other way
    private boolean fieldCentricFlipped;
    private boolean slowMode;
    private final Rates moveRate, turnRate;
    private double forward, right, turn;
    private final EdgeDetector slowHold = new EdgeDetector(() -> slowMode = true, () -> slowMode = false);

    public DriveControl(Drive drive, Gamepad gamepad, boolean ratesEnabled, boolean fieldCentric) {
        this.drive = drive;
        this.gamepad = gamepad;
        this.ratesEnabled = ratesEnabled;
        this.fieldCentric = fieldCentric;
        moveRate = new Rates(ratesEnabled ? moveCenterRate : maxRate, maxRate,
                ratesEnabled ? moveExpo : 0, deadzone);
        turnRate = new Rates(ratesEnabled ? turnCenterRate : maxRate, maxRate,
                ratesEnabled ? turnExpo : 0, deadzone);
    }

    @Override public void update() {
        updateButtons();
        double scale = slowMode ? 0.5 : 1;
        forward = moveRate.apply(-gamepad.left_stick_y) * scale;
        right = moveRate.apply(gamepad.left_stick_x) * scale;
        // Scaled, not clipped, so the whole stick range still does something
        turn = turnRate.apply(gamepad.right_stick_x) * maxTurn * (slowMode ? slowTurnScale : 1);
        if (fieldCentric) {
            double sign = fieldCentricFlipped ? -1 : 1; // Rotate the move 180 deg; turning stays the same
            drive.fieldCentric(sign * forward, sign * right, turn);
        } else {
            drive.robotCentric(forward, right, turn);
        }
    }

    /**
     * MainTeleOp's buttons: slow mode while the left bumper is held. There's no field-centric button for now.
     * Tests can supply their own mappings while sharing stick processing.
     */
    protected void updateButtons() {
        slowHold.update(gamepad.left_bumper);
    }

    public void toggleSlowMode() { slowMode = !slowMode; }
    public void toggleFieldCentric() { fieldCentric = !fieldCentric; }
    /** True on blue: field-centric forward/right are rotated 180 deg for the driver on the other side. */
    public void setFieldCentricFlipped(boolean flipped) { fieldCentricFlipped = flipped; }

    @Override public void addTelemetry(Telemetry t) {
        t.addData("Rates", ratesEnabled);
        t.addData("Field Centric", fieldCentric);
        t.addData("Field Centric Flipped (blue)", fieldCentricFlipped);
        t.addData("Slow Mode", slowMode);
        t.addData("Stick forward/right/turn", "%.2f / %.2f / %.2f",
                -gamepad.left_stick_y, gamepad.left_stick_x, gamepad.right_stick_x);
        t.addData("Command forward/right/turn", "%.2f / %.2f / %.2f", forward, right, turn);
    }
}
