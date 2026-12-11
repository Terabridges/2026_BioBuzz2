package org.firstinspires.ftc.teamcode.autonomous.routines;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.subsystems.intake.Ramp;

/** Raises the ramp after leaving a Flower while the next state runs. */
final class FlowerRamp {
    private static final double RAISE_DELAY_SECONDS = 0.5;
    // Side Flower departures raise once the departure path is this far along (Follower.completion(), by
    // distance) instead of after RAISE_DELAY_SECONDS: the 0.5 s raise hit the side Flower (2026-12-10).
    static final double SIDE_FLOWER_RAISE_COMPLETION = 0.4;
    // A path-based raise still goes up if the path ends early (stall, short path) or no path starts this soon.
    private static final double PATH_START_WAIT_SECONDS = 1.0;

    private final AutoContext context;
    private final ElapsedTime raiseTimer = new ElapsedTime();
    private boolean raisePending;
    private double raiseAtCompletion = Double.NaN; // NaN = raise on the timer
    private boolean sawPath;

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
        raiseAtCompletion = Double.NaN;
    }

    /** Raise once the path just started is at least this far along (0-1, by distance). */
    void scheduleRaiseAtCompletion(double completion) {
        scheduleRaise();
        if (!raisePending) return;
        raiseAtCompletion = completion;
        sawPath = false;
    }

    void update() {
        if (!raisePending) return;
        if (Double.isNaN(raiseAtCompletion)) {
            if (raiseTimer.seconds() >= RAISE_DELAY_SECONDS) raise();
            return;
        }
        Follower follower = context.follower;
        if (follower.isBusy()) {
            sawPath = true;
            if (follower.completion() >= raiseAtCompletion) raise();
        } else if (sawPath || raiseTimer.seconds() >= PATH_START_WAIT_SECONDS) {
            raise();
        }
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
