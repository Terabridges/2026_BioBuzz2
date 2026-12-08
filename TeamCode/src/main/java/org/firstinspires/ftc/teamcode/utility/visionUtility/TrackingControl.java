package org.firstinspires.ftc.teamcode.utility.visionUtility;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

public class TrackingControl {
    private static TrackingControl instance;
    Vision vision;
    Robot robot;
    public FollowerManager followerManager;

    boolean isAutoFetching = false;
    final double OVERSHOOT_DISTANCE = 8.0; // Aim 8 inches PAST the ball to keep speed up

    final double FIELD_MIN_Y = 0.0;
    final double FIELD_MAX_Y = 144.0;
    private double minX = 0.0;
    private double maxX = 144.0;
    private static final double CENTERLINE_X = 72.0;
    private static final double CENTERLINE_BUFFER_INCHES = 8.0;

    Pose lastTargetPose = null;

    // Increased to 4.5 to prevent constant velocity profile resets (twitching)
    final double RECALCULATE_THRESHOLD = 4.5;

    // Increased so intake is spinning at full speed before hitting the ball
    final double INTAKE_TRIGGER_RADIUS_INCHES = 12.0;

    // --- Stall Protection Technology ---
    private static final double MIN_PROGRESS_INCHES = 0.25;
    private static final long STALL_NANOS = 350_000_000L;
    private double remainingAtLastProgress = Double.POSITIVE_INFINITY;
    private long lastProgressTime;

    private TrackingControl(Robot robot, FollowerManager followerManager, Vision vision) {
        this.robot = robot;
        this.followerManager = followerManager;
        this.vision = vision;
    }

    public static void initialize(Robot robot, FollowerManager followerManager, Vision vision) {
        instance = new TrackingControl(robot, followerManager, vision);
    }

    public static TrackingControl getInstance() {
        if (instance == null) {
            throw new IllegalStateException("TrackingControl not initialized! Call initialize() in OpMode init.");
        }
        return instance;
    }

    public void setAllianceBounds(Alliance alliance) {
        if (alliance == Alliance.RED) {
            minX = 0.0;
            maxX = CENTERLINE_X - CENTERLINE_BUFFER_INCHES;
        } else {
            minX = CENTERLINE_X + CENTERLINE_BUFFER_INCHES;
            maxX = 144.0;
        }
    }

    public void resetFieldBounds() {
        minX = 0.0;
        maxX = 144.0;
    }

    public boolean isPoseWithinBounds(Pose pose) {
        return pose.x() >= minX && pose.x() <= maxX
                && pose.y() >= FIELD_MIN_Y && pose.y() <= FIELD_MAX_Y;
    }

    public boolean isAutoFetching() {
        return isAutoFetching;
    }

    public void startFetching() {
        boolean autoRunning = isAutoFetching ||
                (this.robot.activeAutoCommand != null && this.robot.activeAutoCommand.isScheduled());

        if (!autoRunning) {
            isAutoFetching = true;
            lastTargetPose = null;

            // Reset Stall Monitor
            remainingAtLastProgress = Double.POSITIVE_INFINITY;
            lastProgressTime = System.nanoTime();

            Follower follower = followerManager.follower();
            Pose rawTarget = vision.getBestClusterPose(follower.pose(), 0);

            // UPDATED: Now safely checks for null first
            if (rawTarget == null || !isPoseWithinBounds(rawTarget)) {
                isAutoFetching = false;
                return;
            }
            double safeStartX = Math.max(minX, Math.min(maxX, rawTarget.x()));
            double safeStartY = Math.max(FIELD_MIN_Y, Math.min(FIELD_MAX_Y, rawTarget.y()));
            Pose target = new Pose(safeStartX, safeStartY, rawTarget.heading());

            Path path = vision.driveToBestCluster(follower.pose(), target);

            lastTargetPose = target;

            Command waitUntilNearBall = waitUntil(() -> {
                if (lastTargetPose == null) return false;
                Pose current = follower.pose();
                return Math.hypot(lastTargetPose.x() - current.x(), lastTargetPose.y() - current.y()) <= INTAKE_TRIGGER_RADIUS_INCHES;
            });

            this.robot.activeAutoCommand = Groups.sequential(
                    Groups.race(
                            follow(follower, path),
                            Groups.sequential(
                                    waitUntilNearBall,
                                    instant(() -> robot.intake.spinner.setSpinnerSpinIn()),
                                    waitMs(750)
                            ),
                            waitMs(3500)
                    ),
                    instant(() -> {
                        robot.intake.spinner.setSpinnerSpinZero();
                        follower.manual();
                        isAutoFetching = false;
                        lastTargetPose = null;
                    })
            );

            this.robot.activeAutoCommand.schedule();
        }
    }

    public void update() {
        if (!isAutoFetching) return;

        Follower follower = followerManager.follower();

        // 1. STALL MONITOR (Using Pedro remainingDistance and nanoTime logic)
        long now = System.nanoTime();
        double remaining = follower.remainingDistance();

        if (Double.isFinite(remaining) && remainingAtLastProgress - remaining >= MIN_PROGRESS_INCHES) {
            remainingAtLastProgress = remaining;
            lastProgressTime = now;
        } else if (now - lastProgressTime >= STALL_NANOS) {
            // Robot hasn't made 0.25 inches of progress down the path in 350ms
            cancelFetching();

            // Replicate the safety shutdown from StallProtectedPathAction
            follower.drivetrain.stop();
            return;
        }

        trackMovingPollen();

        if (this.robot.activeAutoCommand != null && !this.robot.activeAutoCommand.isScheduled()) {
            isAutoFetching = false;
            lastTargetPose = null;
        }
    }

    public void cancelFetching() {
        isAutoFetching = false;
        lastTargetPose = null;
        followerManager.follower().manual();
        if (this.robot.activeAutoCommand != null) {
            Scheduler.cancel(this.robot.activeAutoCommand);
        }
    }

    private void trackMovingPollen() {
        Follower follower = followerManager.follower();
        Pose rawTarget = vision.getBestClusterPose(follower.pose(), 0.0);

        // UPDATED: Simply checks if the pose exists, removing the (0, 0) check
        if (rawTarget != null) {

            // DISTRACTION CHECK: If new target jumps > 6 inches, ignore it (keeps lock on original)
            if (lastTargetPose != null && Math.hypot(rawTarget.x() - lastTargetPose.x(), rawTarget.y() - lastTargetPose.y()) > 6.0) return;

            // BLIND SPOT COMMIT: If robot is within 15 inches, stop updating camera to prevent losing it under the intake
            if (Math.hypot(rawTarget.x() - follower.pose().x(), rawTarget.y() - follower.pose().y()) < 15.0) return;

            boolean shouldUpdatePath = (lastTargetPose == null) ||
                    (Math.hypot(rawTarget.x() - lastTargetPose.x(), rawTarget.y() - lastTargetPose.y()) > RECALCULATE_THRESHOLD);

            if (shouldUpdatePath) {
                double angleToBall = Math.atan2(rawTarget.y() - follower.pose().y(), rawTarget.x() - follower.pose().x());
                double overshotX = rawTarget.x() + (Math.cos(angleToBall) * OVERSHOOT_DISTANCE);
                double overshotY = rawTarget.y() + (Math.sin(angleToBall) * OVERSHOOT_DISTANCE);

                // Apply strict boundary clamp to the DYNAMIC target
                if (!isPoseWithinBounds(rawTarget)) return;
                double safeX = Math.max(minX, Math.min(maxX, overshotX));
                double safeY = Math.max(FIELD_MIN_Y, Math.min(FIELD_MAX_Y, overshotY));

                Pose safeTarget = new Pose(safeX, safeY, rawTarget.heading());
                Path safePath = vision.driveToBestCluster(follower.pose(), safeTarget);

                follower.follow(safePath);
                lastTargetPose = rawTarget;

                // Note: Not resetting Stall Monitor progress here. If the robot is against the wall,
                // generating a new path into the wall shouldn't reset the 350ms stall timer.
            }
        }
    }
}