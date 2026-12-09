package org.firstinspires.ftc.teamcode.autonomous.routines;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.subsystems.intake.Ramp;

/** Raises the ramp after leaving a Flower while the next state runs. */
final class FlowerRamp {
    private static final double RAISE_DELAY_SECONDS = 0.5;

    private final AutoContext context;
    private final ElapsedTime raiseTimer = new ElapsedTime();
    private boolean raisePending;

    FlowerRamp(AutoContext context) {
        this.context = context;
    }

    void lower() {
        raisePending = false;
        context.runMechanism(robot -> {
            Ramp ramp = robot.intake.ramp;
            ramp.setRampDown();
            ramp.update();
        });
    }

    void scheduleRaise() {
        if (context.mode == AutoContext.Mode.PATH_TEST) return;
        raiseTimer.reset();
        raisePending = true;
    }

    void update() {
        if (raisePending && raiseTimer.seconds() >= RAISE_DELAY_SECONDS) raise();
    }

    boolean isRaisePending() { return raisePending; }

    void raise() {
        raisePending = false;
        context.runMechanism(robot -> {
            Ramp ramp = robot.intake.ramp;
            ramp.setRampUp();
            ramp.update();
        });
    }
}
