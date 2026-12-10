package org.firstinspires.ftc.teamcode.autonomous.framework;

/**
 * Contract for a complete autonomous strategy. start begins the sequence, update
 * advances it without blocking, and stop cancels/cleans up active actions.
 * state and result expose progress to the common OpMode telemetry.
 * The OpMode updates the follower and Robot; the routine issues commands and checks
 * completion without updating those objects a second time.
 */
public interface AutoRoutine {
    enum Result { READY, RUNNING, SUCCEEDED, TIMED_OUT, CANCELLED }

    enum HiveCheck {
        WAIT_FOR_HIVE, CHECK_GARDEN_HIVE, CHECK_START_SIDE_HIVE,
        WAIT_FOR_HIVE_PRELOAD, WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN,
        CHECK_HIVE_AFTER_SIDE_FLOWER, CHECK_HIVE_AFTER_GARDEN;

        public StartSide targetSide(StartSide startSide) {
            return this == CHECK_GARDEN_HIVE ? startSide.opposite() : startSide;
        }
    }

    void start();
    void update();
    void stop();

    /**
     * Stop for the timed park (BaseAutoOpMode). Like stop, but leaves a lowered Flower ramp down: the robot may
     * still be at a Flower, and raising the ramp there hits it. The OpMode raises it once the park drive has
     * pulled away.
     */
    default void stopForDeadlinePark() { stop(); }
    Result result();
    String state();

    /** Active AprilTag check for diagnostics, including any drive into its check pose. */
    default HiveCheck hiveCheck() { return null; }
    default boolean isParking() { return false; }

    default boolean hasParked() { return false; }

    default boolean isFinished() {
        return result() == Result.SUCCEEDED || result() == Result.TIMED_OUT
                || result() == Result.CANCELLED;
    }
}
