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
import com.qualcomm.robotcore.util.ElapsedTime;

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
    final double OVERSHOOT_DISTANCE = 8.0;

    final double ROBOT_RADIUS_INCHES = 10.5;
    final double FIELD_MIN_Y = 0.0 + ROBOT_RADIUS_INCHES;
    final double FIELD_MAX_Y = 144.0 - ROBOT_RADIUS_INCHES;

    private static final double RED_BAR_X = 46.5;
    private static final double BLUE_BAR_X = 95.0;
    private static final double BAR_SIDE_DEADBAND_INCHES = 2.2;
    private static final double SIDE_CLAMP_THRESHOLD_INCHES = 1.5;

    private double minX = 0.0 + ROBOT_RADIUS_INCHES;
    private double maxX = 144.0 - ROBOT_RADIUS_INCHES;
    private static final double CENTERLINE_X = 72.0;
    private static final double CENTERLINE_BUFFER_INCHES = 8.0;

    Pose lastTargetPose = null;
    private boolean isFollowingAvoidanceCurve = false;

    final double RECALCULATE_THRESHOLD = 4.5;
    final double INTAKE_TRIGGER_RADIUS_INCHES = 12.0;

    private static final double MAX_TRACKING_OMEGA_RAD_PER_SEC = Math.toRadians(45.0);

    private static final double STALL_TIME_SECONDS = 0.65;
    private static final double STALL_TOLERANCE_INCHES = 0.25;
    private static final double STALL_COOLDOWN_SECONDS = 1.0;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime stallCooldownTimer = new ElapsedTime();
    private boolean inStallCooldown = false;
    private double lastStallDistToTarget = Double.POSITIVE_INFINITY;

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
            minX = 0.0 + ROBOT_RADIUS_INCHES;
            maxX = CENTERLINE_X - CENTERLINE_BUFFER_INCHES;
        } else {
            minX = CENTERLINE_X + CENTERLINE_BUFFER_INCHES;
            maxX = 144.0 - ROBOT_RADIUS_INCHES;
        }
    }

    public void resetFieldBounds() {
        minX = 0.0 + ROBOT_RADIUS_INCHES;
        maxX = 144.0 - ROBOT_RADIUS_INCHES;
    }

    public boolean isAutoFetching() {
        return isAutoFetching;
    }

    private boolean shouldSnapLeft(double barX, double rawBallX, double robotX) {
        // Readings within 2.2" of bar centerline overlap the bar/bracket, so keep them on the robot's side
        if (Math.abs(rawBallX - barX) < BAR_SIDE_DEADBAND_INCHES && Math.abs(robotX - barX) > 0.5) {
            return robotX < barX;
        }
        return rawBallX < barX;
    }

    private Pose getSafeTargetPose(double targetX, double targetY, double heading, double rawBallX, double robotX) {
        double clampedX = Math.max(minX, Math.min(maxX, targetX));
        double clampedY = Math.max(FIELD_MIN_Y, Math.min(FIELD_MAX_Y, targetY));

        if (clampedY >= 51.0 - ROBOT_RADIUS_INCHES && clampedY <= 90.0 + ROBOT_RADIUS_INCHES) {
            if (Math.abs(clampedX - RED_BAR_X) < ROBOT_RADIUS_INCHES) {
                boolean snapLeft = shouldSnapLeft(RED_BAR_X, rawBallX, robotX);
                clampedX = snapLeft ? (RED_BAR_X - ROBOT_RADIUS_INCHES) : (RED_BAR_X + ROBOT_RADIUS_INCHES);
            } else if (Math.abs(clampedX - BLUE_BAR_X) < ROBOT_RADIUS_INCHES) {
                boolean snapLeft = shouldSnapLeft(BLUE_BAR_X, rawBallX, robotX);
                clampedX = snapLeft ? (BLUE_BAR_X - ROBOT_RADIUS_INCHES) : (BLUE_BAR_X + ROBOT_RADIUS_INCHES);
            }
        }
        return new Pose(clampedX, clampedY, heading);
    }

    private Pose computeOvershotTarget(Pose robotPose, Pose baseTarget, Pose rawTarget, double rawHeading, double rawBallX) {
        // If clamped sideways off a bar, stop right beside the ball so the intake faces it directly
        if (Math.abs(baseTarget.x() - rawTarget.x()) > SIDE_CLAMP_THRESHOLD_INCHES) {
            return baseTarget;
        }

        boolean crossesBar = (robotPose.x() - RED_BAR_X) * (baseTarget.x() - RED_BAR_X) < 0
                || (robotPose.x() - BLUE_BAR_X) * (baseTarget.x() - BLUE_BAR_X) < 0;

        double overshotX;
        double overshotY;
        if (crossesBar) {
            double avgY = (robotPose.y() + baseTarget.y()) / 2.0;
            double dirY = (avgY > 70.5) ? -1.0 : 1.0;
            overshotX = baseTarget.x();
            overshotY = baseTarget.y() + (dirY * OVERSHOOT_DISTANCE);
        } else {
            double angleToBall;
            // Anti-Singularity Check: Prevents atan2(0,0) from defaulting to 0 degrees when close
            if (Math.hypot(baseTarget.x() - robotPose.x(), baseTarget.y() - robotPose.y()) < 1.0) {
                angleToBall = robotPose.heading();
            } else {
                angleToBall = Math.atan2(baseTarget.y() - robotPose.y(), baseTarget.x() - robotPose.x());
            }
            overshotX = baseTarget.x() + (Math.cos(angleToBall) * OVERSHOOT_DISTANCE);
            overshotY = baseTarget.y() + (Math.sin(angleToBall) * OVERSHOOT_DISTANCE);
        }

        return getSafeTargetPose(overshotX, overshotY, rawHeading, rawBallX, robotPose.x());
    }

    public void startFetching() {
        if (inStallCooldown && stallCooldownTimer.seconds() < STALL_COOLDOWN_SECONDS) return;
        inStallCooldown = false;

        boolean autoRunning = isAutoFetching || (this.robot.activeAutoCommand != null && this.robot.activeAutoCommand.isScheduled());

        if (!autoRunning) {
            isAutoFetching = true;
            lastTargetPose = null;
            isFollowingAvoidanceCurve = false;
            lastStallDistToTarget = Double.POSITIVE_INFINITY;
            stallTimer.reset();

            Follower follower = followerManager.follower();
            Pose currentPose = follower.pose();
            Pose rawTarget = vision.getBestClusterPose(currentPose, 0);

            if (rawTarget == null) {
                isAutoFetching = false;
                return;
            }

            double rawBallX = rawTarget.x();
            Pose baseTarget = getSafeTargetPose(rawTarget.x(), rawTarget.y(), rawTarget.heading(), rawBallX, currentPose.x());
            Pose safeTarget = computeOvershotTarget(currentPose, baseTarget, rawTarget, rawTarget.heading(), rawBallX);

            double startX = currentPose.x();
            double startY = currentPose.y();
            boolean nearRed = (startX < 58.0 && safeTarget.x() > 35.0) || (startX > 35.0 && safeTarget.x() < 58.0);
            boolean nearBlue = (startX < 106.0 && safeTarget.x() > 83.0) || (startX > 83.0 && safeTarget.x() < 106.0);
            boolean inYZone = (Math.max(startY, safeTarget.y()) > 40.0) && (Math.min(startY, safeTarget.y()) < 100.0);
            isFollowingAvoidanceCurve = (nearRed || nearBlue) && inYZone;

            Path path = vision.driveToBestCluster(currentPose, safeTarget, baseTarget, rawTarget);
            lastTargetPose = baseTarget;

            Command waitUntilNearBall = waitUntil(() -> {
                if (lastTargetPose == null) return false;
                Pose current = follower.pose();
                return Math.hypot(lastTargetPose.x() - current.x(), lastTargetPose.y() - current.y()) <= INTAKE_TRIGGER_RADIUS_INCHES;
            });

            this.robot.activeAutoCommand = Groups.sequential(
                    Groups.parallel(
                            Groups.race(follow(follower, path), waitMs(3500)),
                            Groups.sequential(waitUntilNearBall, instant(() -> robot.intake.spinner.setSpinnerSpinIn()))
                    ),
                    waitMs(1000),
                    instant(() -> {
                        robot.intake.spinner.setSpinnerSpinZero();
                        follower.stop();
                        follower.drivetrain.stop();
                        follower.manual();
                        isAutoFetching = false;
                        lastTargetPose = null;
                        isFollowingAvoidanceCurve = false;
                    })
            );

            this.robot.activeAutoCommand.schedule();
        }
    }

    public void update() {
        if (!isAutoFetching) return;

        Follower follower = followerManager.follower();
        Pose currentPose = follower.pose();

        if (lastTargetPose != null) {
            double currentDist = Math.hypot(lastTargetPose.x() - currentPose.x(), lastTargetPose.y() - currentPose.y());
            if (lastStallDistToTarget - currentDist >= STALL_TOLERANCE_INCHES) {
                lastStallDistToTarget = currentDist;
                stallTimer.reset();
            } else if (stallTimer.seconds() >= STALL_TIME_SECONDS) {
                inStallCooldown = true;
                stallCooldownTimer.reset();
                cancelFetching();
                return;
            }
        }

        trackMovingPollen();

        if (this.robot.activeAutoCommand != null && !this.robot.activeAutoCommand.isScheduled()) {
            isAutoFetching = false;
            lastTargetPose = null;
            isFollowingAvoidanceCurve = false;
        }
    }

    public void cancelFetching() {
        isAutoFetching = false;
        lastTargetPose = null;
        isFollowingAvoidanceCurve = false;
        if (this.robot.activeAutoCommand != null) Scheduler.cancel(this.robot.activeAutoCommand);
        Follower follower = followerManager.follower();
        follower.stop();
        follower.drivetrain.stop();
        follower.manual();
    }

    private void trackMovingPollen() {
        Follower follower = followerManager.follower();
        if (follower.velocity() != null && Math.abs(follower.velocity().omega) > MAX_TRACKING_OMEGA_RAD_PER_SEC) return;

        if (isFollowingAvoidanceCurve) {
            if (lastTargetPose != null) {
                double distToTarget = Math.hypot(lastTargetPose.x() - follower.pose().x(), lastTargetPose.y() - follower.pose().y());
                if (distToTarget > 8.0) return;
            }
            isFollowingAvoidanceCurve = false;
        }

        Pose currentPose = follower.pose();
        Pose rawTarget = vision.getBestClusterPose(currentPose, 0.0);

        if (rawTarget != null) {
            double rawBallX = rawTarget.x();
            Pose clampedTarget = getSafeTargetPose(rawTarget.x(), rawTarget.y(), rawTarget.heading(), rawBallX, currentPose.x());

            if (lastTargetPose != null && Math.hypot(clampedTarget.x() - lastTargetPose.x(), clampedTarget.y() - lastTargetPose.y()) > 6.0) return;
            if (Math.hypot(clampedTarget.x() - currentPose.x(), clampedTarget.y() - currentPose.y()) < 15.0) return;

            boolean shouldUpdatePath = (lastTargetPose == null) || (Math.hypot(clampedTarget.x() - lastTargetPose.x(), clampedTarget.y() - lastTargetPose.y()) > RECALCULATE_THRESHOLD);

            if (shouldUpdatePath) {
                Pose safeTarget = computeOvershotTarget(currentPose, clampedTarget, rawTarget, clampedTarget.heading(), rawBallX);
                Path safePath = vision.driveToBestCluster(currentPose, safeTarget, clampedTarget, rawTarget);

                follower.follow(safePath);
                lastTargetPose = clampedTarget;
                lastStallDistToTarget = Double.POSITIVE_INFINITY;
            }
        }
    }
}