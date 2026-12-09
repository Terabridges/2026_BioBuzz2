package org.firstinspires.ftc.teamcode.autonomous.routines;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import java.util.function.LongSupplier;
import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;

/** A single straight retreat and return after pickup progress stalls. */
final class PickupMovement {
    enum Location {
        GARDEN(1.5, 250_000_000L),
        FLOWER(1.0, 300_000_000L);

        final double retreatInches;
        final long pauseNanos;

        Location(double retreatInches, long pauseNanos) {
            this.retreatInches = retreatInches;
            this.pauseNanos = pauseNanos;
        }
    }

    private static final double MOVE_TOLERANCE_INCHES = 0.35;
    private static final long MOVE_TIMEOUT_NANOS = 400_000_000L;
    private enum Phase { IDLE, COLLECTING, BACKING_UP, RETURNING, SETTLING, SETTLED }

    private final AutoContext context;
    private final Follower follower;
    private final LongSupplier nanoTime;
    private Phase phase = Phase.IDLE;
    private Location location;
    private Pose pickupPose;
    private Pose retreatPose;
    private long phaseStarted;
    private int highestCount;

    PickupMovement(AutoContext context) {
        this(context, System::nanoTime);
    }

    PickupMovement(AutoContext context, LongSupplier nanoTime) {
        this.context = context;
        this.follower = context.follower;
        this.nanoTime = nanoTime;
    }

    boolean canLeave(boolean approachFinished, Action collection, Location location) {
        if (phase == Phase.IDLE) {
            if (!approachFinished) return false;
            this.location = location;
            pickupPose = follower.pose();
            double heading = pickupPose.heading();
            retreatPose = new Pose(pickupPose.x() - location.retreatInches * Math.cos(heading),
                    pickupPose.y() - location.retreatInches * Math.sin(heading), heading);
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
            case BACKING_UP: return "Backing up";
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
                int count = spinner.getBallCount();
                if (count > highestCount || (location == Location.FLOWER && spinner.areAllBeamsBlocked())) {
                    highestCount = Math.max(count, highestCount);
                    phaseStarted = now;
                } else if (now - phaseStarted >= location.pauseNanos) {
                    follower.hold(retreatPose);
                    advanceTo(Phase.BACKING_UP, now);
                }
                break;
            case BACKING_UP:
                if (legFinished(retreatPose, now)) {
                    follower.hold(pickupPose);
                    advanceTo(Phase.RETURNING, now);
                }
                break;
            case RETURNING:
                if (legFinished(pickupPose, now)) advanceTo(Phase.SETTLING, now);
                break;
            case SETTLING:
                if (now - phaseStarted >= location.pauseNanos) advanceTo(Phase.SETTLED, now);
                break;
            default:
                break;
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
