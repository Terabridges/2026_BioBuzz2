package org.firstinspires.ftc.teamcode.actions;

import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;

/** Collects to an absolute ball count. The routine can run this alongside a path. */
public final class CollectAction implements Action {
    private final Intake intake;
    private final int targetCount;
    private final double timeoutSeconds;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime fullTimer = new ElapsedTime();
    private final double fullDelaySeconds;
    private final boolean pauseForFullLoad;
    private final BooleanSupplier canFinishFullLoad;
    private boolean targetReached;
    private Result result = Result.READY;

    public CollectAction(Intake intake, int targetCount, double timeoutSeconds) {
        this(intake, targetCount, timeoutSeconds, 0);
    }

    public CollectAction(Intake intake, int targetCount, double timeoutSeconds, double fullDelaySeconds) {
        this(intake, targetCount, timeoutSeconds, fullDelaySeconds, false, () -> true);
    }

    /** Keep the intake running through the corner retry, even if three balls are already counted. */
    public static CollectAction forGarden(Intake intake, double timeoutSeconds, double fullDelaySeconds,
                                          BooleanSupplier canFinishFullLoad) {
        return new CollectAction(intake, Spinner.MAX_BALLS, timeoutSeconds, fullDelaySeconds,
                false, canFinishFullLoad);
    }

    /**
     * Collects until all three beams are blocked (4 balls), stopping the intake for the confirmation window.
     * The stop was needed while the old straddle rule undercounted with the spinner running (removed 2026-12-09).
     */
    public static CollectAction forFlower(Intake intake, double timeoutSeconds, double fullDelaySeconds) {
        return new CollectAction(intake, Spinner.MAX_BALLS, timeoutSeconds, fullDelaySeconds, true, () -> true);
    }

    private CollectAction(Intake intake, int targetCount, double timeoutSeconds, double fullDelaySeconds,
                          boolean pauseForFullLoad, BooleanSupplier canFinishFullLoad) {
        if (targetCount < 1 || targetCount > Spinner.MAX_BALLS || !Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0) {
            throw new IllegalArgumentException("Collection needs a target of 1–" + Spinner.MAX_BALLS + " balls and a positive, finite timeout");
        }
        if (!Double.isFinite(fullDelaySeconds) || fullDelaySeconds < 0) {
            throw new IllegalArgumentException("Collection delay must be finite and nonnegative");
        }
        this.intake = intake;
        this.targetCount = targetCount;
        this.timeoutSeconds = timeoutSeconds;
        this.fullDelaySeconds = fullDelaySeconds;
        this.pauseForFullLoad = pauseForFullLoad;
        this.canFinishFullLoad = canFinishFullLoad;
    }

    @Override public void start() {
        timer.reset();
        targetReached = false;
        result = Result.RUNNING;
        intake.collect();
    }

    @Override public void update() {
        if (result != Result.RUNNING) return;
        boolean countReached = intake.spinner.getBallCount() >= targetCount;
        boolean readyToConfirm = pauseForFullLoad ? intake.spinner.areAllBeamsBlocked() : countReached;
        if (readyToConfirm && !targetReached) {
            fullTimer.reset();
            if (pauseForFullLoad) intake.stopCollecting();
        } else if (!readyToConfirm && targetReached && pauseForFullLoad) {
            intake.collect();
        }
        targetReached = readyToConfirm;

        // Give a load that looks full at the deadline its short confirmation window.
        if (targetReached && fullTimer.seconds() < fullDelaySeconds) return;
        boolean timedOut = timer.seconds() >= timeoutSeconds;
        if (targetReached && countReached && (timedOut || canFinishFullLoad.getAsBoolean())) {
            finish(Result.SUCCEEDED);
        } else if (timedOut) {
            finish(Result.TIMED_OUT);
        }
    }

    @Override public Result result() { return result; }
    @Override public void stop() {
        if (result == Result.RUNNING) finish(Result.CANCELLED);
        else if (result == Result.READY) result = Result.CANCELLED;
    }

    private void finish(Result outcome) {
        result = outcome;
        intake.stopCollecting();
    }
}
