package org.firstinspires.ftc.teamcode.actions;

import com.qualcomm.robotcore.util.ElapsedTime;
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
    private boolean targetReached;
    private Result result = Result.READY;

    /** How long autos wait for a full load to stay full before the pickup finishes. Briefly 0.25 on 2026-12-09,
     *  back to 0.15 once Spinner's 0.25 s beam 1 hold made a passing ball stop reading as full. */
    public static final double FULL_CONFIRM_SECONDS = 0.15;

    public CollectAction(Intake intake, int targetCount, double timeoutSeconds) {
        this(intake, targetCount, timeoutSeconds, 0);
    }

    public CollectAction(Intake intake, int targetCount, double timeoutSeconds, double fullDelaySeconds) {
        this(intake, targetCount, timeoutSeconds, fullDelaySeconds, false);
    }

    /**
     * Collects until full (all three beams = 4 balls) has held for fullDelaySeconds, keeping the intake running.
     * Until 2026-12-09 it also waited for PickupMovement's strafe even when already full. PickupMovement now
     * strafes only when not full after 0.75 s, and this finishes as soon as the load is confirmed, even mid-strafe.
     */
    public static CollectAction forGarden(Intake intake, double timeoutSeconds, double fullDelaySeconds) {
        return new CollectAction(intake, Spinner.MAX_BALLS, timeoutSeconds, fullDelaySeconds, false);
    }

    /**
     * Collects until all three beams are blocked (4 balls), stopping the intake for the confirmation window.
     * The stop was needed while the old straddle rule undercounted with the spinner running (removed 2026-12-09).
     */
    public static CollectAction forFlower(Intake intake, double timeoutSeconds, double fullDelaySeconds) {
        return new CollectAction(intake, Spinner.MAX_BALLS, timeoutSeconds, fullDelaySeconds, true);
    }

    private CollectAction(Intake intake, int targetCount, double timeoutSeconds, double fullDelaySeconds,
                          boolean pauseForFullLoad) {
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
        if (targetReached && countReached) {
            finish(Result.SUCCEEDED);
        } else if (timer.seconds() >= timeoutSeconds) {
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
