package org.firstinspires.ftc.teamcode.actions;

import com.bylazar.configurables.annotations.Configurable;
import com.sfdev.assembly.state.StateMachine;
import com.sfdev.assembly.state.StateMachineBuilder;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;

/** Feeds a batch after spin-up and readiness. Ball count indicates feed completion, not scoring. */
@Configurable
public final class ShootAction implements Action {
    public static double postPathDelaySeconds = 0.5;
    private static final double PRELOAD_TIMEOUT_FEED_SECONDS = 1.0;
    private static final double EMPTY_CONFIRM_SECONDS = 0.2;
    private enum Phase { WAITING_FOR_FEED, FEEDING, CONFIRMING_EMPTY, DONE }

    private final Outtake outtake;
    private final Intake intake;
    private final BooleanSupplier feedingAllowed;
    private final boolean preload;
    private final BooleanSupplier preloadAim;
    private boolean preloadAimOn;
    private final double timeoutSeconds;
    private final DoubleSupplier startDelaySeconds;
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
        this(outtake, intake, feedingAllowed, timeoutSeconds, skipEmptyBatch, () -> 0, false, () -> false);
    }

    /** The auto preload uses the standard shot delay and waits for stable flywheel speed. */
    public static ShootAction preload(Outtake outtake, Intake intake, BooleanSupplier feedingAllowed,
                                      double timeoutSeconds) {
        return new ShootAction(outtake, intake, feedingAllowed, timeoutSeconds, false,
                () -> postPathDelaySeconds, true, () -> true);
    }

    public static ShootAction afterPath(Outtake outtake, Intake intake, double timeoutSeconds,
                                        boolean skipEmptyBatch) {
        return afterPath(outtake, intake, timeoutSeconds, skipEmptyBatch, () -> true);
    }

    public static ShootAction afterPath(Outtake outtake, Intake intake, double timeoutSeconds,
                                        boolean skipEmptyBatch, BooleanSupplier usePostPathDelay) {
        return afterPath(outtake, intake, timeoutSeconds, skipEmptyBatch, usePostPathDelay, () -> false);
    }

    /**
     * preloadAim (read at start): add the preload's aim offset (Outtake.autoPreloadTurretOffsetDeg) for this shot
     * too, for shots from about where the preload was shot (Three Tip's start-side shots, 2026-12-10).
     */
    public static ShootAction afterPath(Outtake outtake, Intake intake, double timeoutSeconds,
                                        boolean skipEmptyBatch, BooleanSupplier usePostPathDelay,
                                        BooleanSupplier preloadAim) {
        return new ShootAction(outtake, intake, () -> true, timeoutSeconds, skipEmptyBatch,
                () -> usePostPathDelay.getAsBoolean() ? postPathDelaySeconds : 0, false, preloadAim);
    }

    private ShootAction(Outtake outtake, Intake intake, BooleanSupplier feedingAllowed,
                        double timeoutSeconds, boolean skipEmptyBatch, DoubleSupplier startDelaySeconds,
                        boolean preload, BooleanSupplier preloadAim) {
        if (!Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0) {
            throw new IllegalArgumentException("Shooting requires a positive, finite timeout");
        }
        this.outtake = outtake;
        this.intake = intake;
        this.feedingAllowed = feedingAllowed;
        this.preload = preload;
        this.preloadAim = preloadAim;
        this.timeoutSeconds = timeoutSeconds;
        this.startDelaySeconds = startDelaySeconds;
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
        double configuredDelay = startDelaySeconds.getAsDouble();
        delaySeconds = Double.isFinite(configuredDelay) ? Math.max(0, configuredDelay) : 0;
        timer.reset();
        machine.setState(Phase.WAITING_FOR_FEED);
        machine.start();
        result = Result.RUNNING;
        preloadAimOn = preloadAim.getAsBoolean();
        if (preloadAimOn) outtake.setPreloadAimOffset(true); // aim autoPreloadTurretOffsetDeg to the left
    }

    @Override public void update() {
        if (result != Result.RUNNING) return;
        double shotElapsed = timer.seconds() - delaySeconds;
        if (shotElapsed < 0) return;
        boolean pastTimeout = shotElapsed >= timeoutSeconds;
        if (pastTimeout && (!preload || shotElapsed >= timeoutSeconds + PRELOAD_TIMEOUT_FEED_SECONDS)) {
            finish(Result.TIMED_OUT);
            return;
        }

        machine.update();
        if (machine.getState() == Phase.DONE) {
            finish(Result.SUCCEEDED);
            return;
        }

        // Outtake owns the readiness checks and retains the feed latch across normal RPM dips.
        if (!feedingAllowed.getAsBoolean()) {
            outtake.stopFiring();
            return;
        }
        outtake.setConfirmingEmpty(machine.getState() == Phase.CONFIRMING_EMPTY);
        if (pastTimeout) outtake.requestFireWithoutSpeedCheck();
        else if (preload) outtake.requestFireAtSettledSpeed();
        else outtake.requestFire();
    }

    @Override public Result result() { return result; }
    @Override public void stop() {
        if (result == Result.RUNNING) finish(Result.CANCELLED);
        else if (result == Result.READY) result = Result.CANCELLED;
    }

    private void finish(Result outcome) {
        machine.stop();
        result = outcome;
        if (preloadAimOn) outtake.setPreloadAimOffset(false);
        outtake.stopFiring();
        intake.stopFeed();
    }
}
