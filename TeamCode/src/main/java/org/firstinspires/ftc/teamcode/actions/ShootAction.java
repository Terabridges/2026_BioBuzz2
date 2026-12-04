package org.firstinspires.ftc.teamcode.actions;

import com.bylazar.configurables.annotations.Configurable;
import com.sfdev.assembly.state.StateMachine;
import com.sfdev.assembly.state.StateMachineBuilder;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;

/** Feeds a batch after spin-up and readiness. Ball count indicates feed completion, not scoring. */
@Configurable
public final class ShootAction implements Action {
    public static double postPathDelaySeconds = 0.5;
    private static final double EMPTY_CONFIRM_SECONDS = 0.2;
    private enum Phase { WAITING_FOR_FEED, FEEDING, CONFIRMING_EMPTY, DONE }

    private final Outtake outtake;
    private final Intake intake;
    private final BooleanSupplier feedingAllowed;
    private final double timeoutSeconds;
    private final BooleanSupplier usePostPathDelay;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime emptyTimer = new ElapsedTime();
    private final StateMachine machine;
    private Result result = Result.READY;
    private double delaySeconds;

    public ShootAction(Outtake outtake, Intake intake, BooleanSupplier feedingAllowed, double timeoutSeconds) {
        this(outtake, intake, feedingAllowed, timeoutSeconds, false);
    }

    public ShootAction(Outtake outtake, Intake intake, BooleanSupplier feedingAllowed,
                       double timeoutSeconds, boolean skipEmptyBatch) {
        this(outtake, intake, feedingAllowed, timeoutSeconds, skipEmptyBatch, () -> false);
    }

    public static ShootAction afterPath(Outtake outtake, Intake intake, double timeoutSeconds,
                                        boolean skipEmptyBatch) {
        return afterPath(outtake, intake, timeoutSeconds, skipEmptyBatch, () -> true);
    }

    public static ShootAction afterPath(Outtake outtake, Intake intake, double timeoutSeconds,
                                        boolean skipEmptyBatch, BooleanSupplier usePostPathDelay) {
        return new ShootAction(outtake, intake, () -> true, timeoutSeconds, skipEmptyBatch, usePostPathDelay);
    }

    private ShootAction(Outtake outtake, Intake intake, BooleanSupplier feedingAllowed,
                        double timeoutSeconds, boolean skipEmptyBatch, BooleanSupplier usePostPathDelay) {
        if (!Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0) {
            throw new IllegalArgumentException("Shooting requires a positive, finite timeout");
        }
        this.outtake = outtake;
        this.intake = intake;
        this.feedingAllowed = feedingAllowed;
        this.timeoutSeconds = timeoutSeconds;
        this.usePostPathDelay = usePostPathDelay;
        machine = new StateMachineBuilder()
                .state(Phase.WAITING_FOR_FEED)
                .transition(() -> (skipEmptyBatch || outtake.isAutomaticFiring()) && !hasBalls(),
                        Phase.CONFIRMING_EMPTY,
                        emptyTimer::reset)
                .transition(outtake::isAutomaticFiring, Phase.FEEDING)
                .state(Phase.FEEDING)
                .transition(() -> !hasBalls(), Phase.CONFIRMING_EMPTY, emptyTimer::reset)
                .state(Phase.CONFIRMING_EMPTY)
                .transition(this::hasBalls, skipEmptyBatch ? Phase.WAITING_FOR_FEED : Phase.FEEDING)
                .transition(() -> emptyTimer.seconds() >= EMPTY_CONFIRM_SECONDS, Phase.DONE)
                .state(Phase.DONE)
                .build();
    }

    private boolean hasBalls() { return intake.spinner.getBallCount() > 0; }

    @Override public void start() {
        double configuredDelay = postPathDelaySeconds;
        delaySeconds = usePostPathDelay.getAsBoolean() && Double.isFinite(configuredDelay)
                ? Math.max(0, configuredDelay) : 0;
        timer.reset();
        machine.setState(Phase.WAITING_FOR_FEED);
        machine.start();
        result = Result.RUNNING;
    }

    @Override public void update() {
        if (result != Result.RUNNING) return;
        double shotElapsed = timer.seconds() - delaySeconds;
        if (shotElapsed < 0) return;
        if (shotElapsed >= timeoutSeconds) {
            finish(Result.TIMED_OUT);
            return;
        }

        machine.update();
        if (machine.getState() == Phase.DONE) {
            finish(Result.SUCCEEDED);
            return;
        }

        // Outtake owns the readiness checks and retains the feed latch across normal RPM dips.
        if (feedingAllowed.getAsBoolean()) outtake.requestFire();
        else outtake.stopFiring();
    }

    @Override public Result result() { return result; }
    @Override public void stop() {
        if (result == Result.RUNNING) finish(Result.CANCELLED);
        else if (result == Result.READY) result = Result.CANCELLED;
    }

    private void finish(Result outcome) {
        machine.stop();
        result = outcome;
        outtake.stopFiring();
        intake.stopFeed();
    }
}
