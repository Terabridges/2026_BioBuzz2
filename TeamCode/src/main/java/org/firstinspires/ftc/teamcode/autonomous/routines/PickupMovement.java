package org.firstinspires.ftc.teamcode.autonomous.routines;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import java.util.function.LongSupplier;
import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;

/**
 * One reset move and return during a pickup. Garden: if not full 0.75 s after collecting starts, strafe 2 in.
 * left and straight back. Flower: if the count stops rising for 0.75 s, back up 1 in. (Three Tip: 1.5) and return. The pickup
 * itself (CollectAction) finishes as soon as the robot is full, even mid-move.
 */
final class PickupMovement {
    enum Location {
        GARDEN(0, 2.0, 250_000_000L), // 2 in. since 2026-12-10; 1 in. on 2026-12-09; 1.5 in. before
        FLOWER(-1.0, 0, 300_000_000L);

        final double forwardInches;
        final double leftInches;
        final long settleNanos;

        Location(double forwardInches, double leftInches, long settleNanos) {
            this.forwardInches = forwardInches;
            this.leftInches = leftInches;
            this.settleNanos = settleNanos;
        }
    }

    private static final long RETRY_DELAY_NANOS = 750_000_000L;
    private static final double MOVE_TOLERANCE_INCHES = 0.35;
    // Each leg (out and back) ends within MOVE_TOLERANCE_INCHES or after this long. 0.6 s since 2026-12-10 (was
    // 0.4 s), when the Garden strafe doubled to 2 in. Shared with the Flower backup.
    private static final long MOVE_TIMEOUT_NANOS = 600_000_000L;
    private enum Phase { IDLE, COLLECTING, MOVING_OUT, RETURNING, SETTLING, SETTLED }

    private final AutoContext context;
    private final Follower follower;
    private final LongSupplier nanoTime;
    private final double flowerBackupInches; // Flower reset move; FLOWER's 1 in. unless a routine picks another
    // Flower reset move drives short paths (TwoTipPaths.flowerResetMove) instead of follower.hold. Three Tip,
    // 2026-12-12: the hold moved only 0.1-0.5 in. of 1 in. in the 0.6 s leg limit (12-12 rlogs).
    private final boolean flowerMovesByPath;
    private Phase phase = Phase.IDLE;
    private Location location;
    private Pose pickupPose;
    private Pose resetPose;
    private long phaseStarted;
    private int highestCount;

    PickupMovement(AutoContext context) {
        this(context, System::nanoTime);
    }

    /**
     * flowerBackupInches: how far the Flower reset move backs up (Three Tip: 1.5 in., 2026-12-12).
     * flowerMovesByPath: drive that move out and back as short paths instead of holding a pose (Three Tip).
     */
    PickupMovement(AutoContext context, double flowerBackupInches, boolean flowerMovesByPath) {
        this(context, System::nanoTime, flowerBackupInches, flowerMovesByPath);
    }

    PickupMovement(AutoContext context, LongSupplier nanoTime) {
        this(context, nanoTime, -Location.FLOWER.forwardInches, false);
    }

    PickupMovement(AutoContext context, LongSupplier nanoTime, double flowerBackupInches,
                   boolean flowerMovesByPath) {
        this.context = context;
        this.follower = context.follower;
        this.nanoTime = nanoTime;
        this.flowerBackupInches = flowerBackupInches;
        this.flowerMovesByPath = flowerMovesByPath;
    }

    boolean canLeave(boolean approachFinished, Action collection, Location location) {
        if (phase == Phase.IDLE) {
            if (!approachFinished) return false;
            this.location = location;
            pickupPose = follower.pose();
            double heading = pickupPose.heading();
            double forward = location == Location.FLOWER ? -flowerBackupInches : location.forwardInches;
            resetPose = new Pose(pickupPose.x() + forward * Math.cos(heading) - location.leftInches * Math.sin(heading),
                    pickupPose.y() + forward * Math.sin(heading) + location.leftInches * Math.cos(heading),
                    heading);
            highestCount = 0;
            advanceTo(Phase.COLLECTING, nanoTime.getAsLong());
            collection.start();
        }

        collection.update();
        if (collection.isFinished()) {
            stop();
            return true;
        }

        context.runMechanism(robot -> updateMovement(robot.intake.spinner));
        return false;
    }

    boolean hasSettledAfterReturn() { return phase == Phase.SETTLED; }

    void stop() {
        if (phase != Phase.IDLE && phase != Phase.COLLECTING) follower.stop();
        phase = Phase.IDLE;
    }

    String activity() {
        switch (phase) {
            case COLLECTING: return "Collecting";
            case MOVING_OUT: return location == Location.GARDEN ? "Strafing left" : "Backing up";
            case RETURNING: return "Returning";
            case SETTLING: return "Settling intake";
            case SETTLED: return "Collecting after return";
            default: return null;
        }
    }

    private void updateMovement(Spinner spinner) {
        long now = nanoTime.getAsLong();
        switch (phase) {
            case COLLECTING:
                if (location == Location.GARDEN) {
                    // Not on the count stalling: a Garden that isn't full after 0.75 s gets its strafe
                    if (!spinner.isFull() && now - phaseStarted >= RETRY_DELAY_NANOS) {
                        follower.hold(resetPose);
                        advanceTo(Phase.MOVING_OUT, now);
                    }
                    break;
                }
                int count = spinner.getBallCount();
                if (count > highestCount || (location == Location.FLOWER && spinner.areAllBeamsBlocked())) {
                    highestCount = Math.max(count, highestCount);
                    phaseStarted = now;
                } else if (now - phaseStarted >= RETRY_DELAY_NANOS) {
                    moveTo(resetPose);
                    advanceTo(Phase.MOVING_OUT, now);
                }
                break;
            case MOVING_OUT:
                if (legFinished(resetPose, now)) {
                    moveTo(pickupPose);
                    advanceTo(Phase.RETURNING, now);
                }
                break;
            case RETURNING:
                if (legFinished(pickupPose, now)) advanceTo(Phase.SETTLING, now);
                break;
            case SETTLING:
                if (now - phaseStarted >= location.settleNanos) advanceTo(Phase.SETTLED, now);
                break;
            default:
                break;
        }
    }

    /** Flower legs as a path when flowerMovesByPath (from where the robot is now), else a held pose. */
    private void moveTo(Pose target) {
        if (location == Location.FLOWER && flowerMovesByPath) {
            follower.follow(TwoTipPaths.flowerResetMove(follower.pose(), target));
        } else {
            follower.hold(target);
        }
    }

    private boolean legFinished(Pose target, long now) {
        return follower.pose().distance(target) <= MOVE_TOLERANCE_INCHES
                || now - phaseStarted >= MOVE_TIMEOUT_NANOS;
    }

    private void advanceTo(Phase next, long now) {
        phase = next;
        phaseStarted = now;
    }
}
