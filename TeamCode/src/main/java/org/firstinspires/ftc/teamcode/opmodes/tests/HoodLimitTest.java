package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.control.outtake.OuttakeControl;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Shooter;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;

/**
 * Moves the hood to its software limits (Shooter.hoodMin / hoodMax) to check them on the robot, with a D-pad
 * offset like MainTeleOp's hood trim (OuttakeControl.hoodOffsetStep per press).
 *
 * Gamepad 1:
 *   A                  hood to min (+ offset)
 *   Y                  hood to max (+ offset)
 *   B                  hood to the middle of min and max (+ offset)
 *   D-pad up / down    offset up / down one step
 *   X                  clear the offset
 *
 * The offset is NOT held inside hoodMin / hoodMax (only 0-1), so it can be used to find new limits: watch for
 * the hood binding. Nothing moves until A or Y is pressed. The flywheel isn't touched.
 */
@TeleOp(name = "Hood Limit Test", group = "Test")
public class HoodLimitTest extends OpMode {

    //---------------- Hardware ----------------
    private Servo hood;

    //---------------- Software ----------------
    private JoinedTelemetry joinedTelemetry;
    private String baseName = "none yet";
    private double basePos = Double.NaN; // the limit picked with A / Y; NaN until the first press
    private double offset = 0;
    private final EdgeDetector aButton = new EdgeDetector(() -> setBase(Shooter.hoodMin, "MIN"));
    private final EdgeDetector yButton = new EdgeDetector(() -> setBase(Shooter.hoodMax, "MAX"));
    private final EdgeDetector upButton = new EdgeDetector(() -> setOffset(offset + OuttakeControl.hoodOffsetStep));
    private final EdgeDetector downButton = new EdgeDetector(() -> setOffset(offset - OuttakeControl.hoodOffsetStep));
    private final EdgeDetector bButton = new EdgeDetector(
            () -> setBase((Shooter.hoodMin + Shooter.hoodMax) / 2, "MIDDLE"));
    private final EdgeDetector xButton = new EdgeDetector(() -> setOffset(0));

    //---------------- OpMode ----------------
    @Override
    public void init() {
        hood = hardwareMap.get(Servo.class, "hood");
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void init_loop() {
        joinedTelemetry.addLine("Hood Limit Test: press Start, then A = min, Y = max, B = middle.");
        addLimitTelemetry();
        joinedTelemetry.update();
    }

    @Override
    public void loop() {
        aButton.update(gamepad1.a);
        yButton.update(gamepad1.y);
        upButton.update(gamepad1.dpad_up);
        downButton.update(gamepad1.dpad_down);
        bButton.update(gamepad1.b);
        xButton.update(gamepad1.x);

        joinedTelemetry.addData("Hood at", Double.isNaN(basePos) ? baseName
                : String.format("%s (%.3f)", baseName, basePos));
        joinedTelemetry.addData("Offset", "%+.3f", offset);
        joinedTelemetry.addData("Hood commanded", "%.3f", hood.getPosition()); // last written; NaN before the first press
        addLimitTelemetry();
        joinedTelemetry.addLine("A: min. Y: max. B: middle. D-pad up/down: offset. X: clear offset.");
        joinedTelemetry.update();
    }

    //---------------- Helpers ----------------
    private void setBase(double pos, String name) {
        basePos = pos;
        baseName = name;
        writeHood();
    }

    private void setOffset(double newOffset) {
        offset = newOffset;
        writeHood();
    }

    private void writeHood() {
        if (Double.isNaN(basePos)) return; // no limit picked yet: keep the offset, don't move
        hood.setPosition(Math.max(0, Math.min(1, basePos + offset)));
    }

    private void addLimitTelemetry() {
        joinedTelemetry.addData("Hood min / max", "%.3f / %.3f", Shooter.hoodMin, Shooter.hoodMax);
    }
}
