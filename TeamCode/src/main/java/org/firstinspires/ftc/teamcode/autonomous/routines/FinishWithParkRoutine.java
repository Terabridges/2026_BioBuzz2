package org.firstinspires.ftc.teamcode.autonomous.routines;

import com.sfdev.assembly.state.StateMachine;
import com.sfdev.assembly.state.StateMachineBuilder;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.paths.ParkPaths;

/** Adds a Loading Zone drive after a routine that finishes at its starting pose. */
public final class FinishWithParkRoutine implements AutoRoutine {
    private enum State { BEFORE_PARK, PARKING, DONE }

    private final AutoContext context;
    private final AutoRoutine precedingRoutine;
    private final StateMachine machine;
    private boolean previousAdvance;
    private boolean advancePressed;
    private Result result = Result.READY;

    public FinishWithParkRoutine(AutoContext context, AutoRoutine precedingRoutine) {
        this.context = context;
        this.precedingRoutine = precedingRoutine;
        machine = new StateMachineBuilder()
                .state(State.BEFORE_PARK)
                .loop(() -> {
                    if (!precedingRoutine.isFinished()) precedingRoutine.update();
                })
                .transition(this::readyToPark, State.PARKING, () ->
                        ParkPaths.followFromCurrentPose(context.follower, context.config.alliance,
                                context.config.parkSpot))
                .state(State.PARKING)
                .transition(() -> !context.follower.isBusy(), State.DONE)
                .state(State.DONE)
                .build();
    }

    @Override public void start() {
        previousAdvance = context.pathTestAdvanceDown();
        advancePressed = false;
        result = Result.RUNNING;
        precedingRoutine.start();
        machine.setState(State.BEFORE_PARK);
        machine.start();
    }

    @Override public void update() {
        if (result != Result.RUNNING) return;
        boolean pressed = context.pathTestAdvanceDown();
        advancePressed = pressed && !previousAdvance;
        previousAdvance = pressed;

        machine.update();
        if (machine.getState() == State.DONE || precedingRoutine.result() == Result.CANCELLED) {
            machine.stop();
            result = precedingRoutine.result();
        }
    }

    private boolean readyToPark() {
        Result precedingResult = precedingRoutine.result();
        return (precedingResult == Result.SUCCEEDED || precedingResult == Result.TIMED_OUT)
                && (context.mode != AutoContext.Mode.PATH_TEST || advancePressed);
    }

    @Override public void stop() {
        machine.stop();
        precedingRoutine.stop();
        if (!isFinished()) result = Result.CANCELLED;
    }

    @Override public void stopForDeadlinePark() {
        machine.stop();
        precedingRoutine.stopForDeadlinePark();
        if (!isFinished()) result = Result.CANCELLED;
    }

    @Override public Result result() { return result; }
    @Override public boolean isParking() { return machine.getState() == State.PARKING; }
    @Override public boolean hasParked() { return machine.getState() == State.DONE; }

    @Override public String state() {
        if (result == Result.TIMED_OUT) return "Parked after shot timeout";
        if (result != Result.RUNNING) return result.name();
        if (machine.getState() == State.PARKING) return "Drive to Park";
        if (context.mode == AutoContext.Mode.PATH_TEST) return "Press A to drive to Park";
        return precedingRoutine.state();
    }
}
