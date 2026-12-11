package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.routines.DoNothingRoutine;
import org.firstinspires.ftc.teamcode.autonomous.routines.FinishWithParkRoutine;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Lights;
import org.firstinspires.ftc.teamcode.utility.BulkReadClock;
import org.firstinspires.ftc.teamcode.utility.ControlHubReads;
import org.firstinspires.ftc.teamcode.utility.visionUtility.HuskyLensHiveTags;
import org.psilynx.psikit.core.Logger;

import java.util.List;

/**
 * Common FTC lifecycle: initialize hardware/follower, accept pre-start selection,
 * start a fresh routine, update it each loop, and stop on completion or Driver Station Stop.
 * Owns manager/Robot updates and status telemetry, not strategy-specific states or paths.
 * Robot owns mechanisms; only FollowerManager updates the drivetrain follower.
 * A started competition auto offers its stopped follower to the next TeleOp.
 * Init-only runs, failed runs, and path tests never publish a handoff.
 * PATH_TEST initializes the follower plus any hardware explicitly used by the diagnostic.
 */
public abstract class BaseAutoOpMode extends OpMode {
    private static final double PARK_DEADLINE_SECONDS = 27.5;
    // On the timed park a lowered Flower ramp goes up this long after the park drive starts, the same delay
    // FlowerRamp uses after leaving a Flower. It used to go up at once, while the robot was still at the
    // Flower, and hit it (2026-12-09).
    private static final double DEADLINE_PARK_RAMP_RAISE_SECONDS = 0.5;
    private static final boolean FLASH_LIGHTS_AFTER_PARK = true;
    private static final long PARK_LIGHT_COLOR_NANOS = 500_000_000L;

    private List<LynxModule> hubs;
    private Follower follower;
    private FollowerManager followerManager;
    private Robot robot;
    private AutoConfig config;
    private AutoRoutine routine;
    private boolean stopped;
    private boolean routineStopped;
    private boolean robotStopped;
    private boolean deadlineParking;
    private boolean deadlineRampRaisePending;
    private final ElapsedTime deadlineParkTimer = new ElapsedTime();
    private boolean started;
    private boolean failed;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private long lastLoopStartNs;
    private Lights parkedLights;
    private long parkLightStartNs;

    protected abstract AutoConfig selectedConfig();
    protected abstract AutoRoutine createRoutine(AutoContext context);

    protected AutoContext.Mode executionMode() { return AutoContext.Mode.COMPETITION; }
    protected boolean pathTestAdvanceDown() { return false; }
    protected void startPathTest(AutoConfig config) {}
    protected void updatePathTest(Pose pose, AutoRoutine routine) {}
    protected void stopPathTest() {}

    /** Path-only diagnostics override this to avoid initializing unrelated hardware. */
    protected boolean usesRobot() { return executionMode() != AutoContext.Mode.PATH_TEST; }
    protected boolean usesParkDeadline() { return false; }
    protected Robot createRobot() { return new Robot(hardwareMap, telemetry); }
    protected Follower createFollower() { return Constants.create(hardwareMap); }
    protected void resetSelection() {}
    protected void updateSelection() {}
    protected void addSelectionTelemetry() {
        telemetry.addData("SELECTED AUTO", config.selectionLabel());
    }

    @Override public final void init() {
        if (follower != null) stop();
        stopped = false;
        routineStopped = false;
        robotStopped = false;
        deadlineParking = false;
        deadlineRampRaisePending = false;
        started = false;
        failed = false;
        robot = null;
        follower = null;
        followerManager = null;
        routine = null;
        FollowerManager.clearHandoff();
        resetSelection();
        // One bulk read per loop (BulkReadClock.update) instead of one hub command per sensor read, and only
        // of the Control Hub: nothing on the Expansion Hub is read (ControlHubReads)
        hubs = ControlHubReads.apply(hardwareMap);
        follower = createFollower();
        followerManager = new FollowerManager(hardwareMap, follower);
        config = selectedConfig();
        follower.setPose(config.startPose);
        showTelemetry();
    }

    @Override public final void init_loop() {
        BulkReadClock.update(hubs); // keeps the cache fresh for anything start() reads
        updateSelection();
        AutoConfig selected = selectedConfig();
        if (!selected.startPose.equals(config.startPose)) follower.setPose(selected.startPose);
        config = selected;
        showTelemetry();
    }

    @Override public final void start() {
        autoTimer.reset();
        // Selection is frozen from here onward; nothing moves in init_loop.
        try {
            if (executionMode() != AutoContext.Mode.PATH_TEST && usesRobot()) {
                robot = createRobot();
                robot.outtake.setMotionSource(follower::pose, follower::velocity);
                robot.outtake.setZoneRequired(false); // The routine picks where to shoot; the zone is for TeleOp
                robot.outtake.setAutonomousAiming(true); // No lead, tighter turret check (see Outtake)
                robot.vision.setHuskyLensEnabled(config.hiveDetectionEnabled);
                robot.toInit();
            }
            follower.setPose(config.startPose);
            routine = createRoutine(new AutoContext(
                    config, follower, robot, executionMode(), this::pathTestAdvanceDown));
            lastLoopStartNs = 0;
            if (executionMode() == AutoContext.Mode.PATH_TEST) startPathTest(config);
            routine.start();
            if (executionMode() == AutoContext.Mode.PATH_TEST) updatePathTest(follower.pose(), routine);
            started = true;
        } catch (RuntimeException failure) {
            stopAfterFailure(failure);
            throw failure;
        }
    }

    @Override public final void loop() {
        if (stopped || (routineStopped && parkedLights == null)) return;
        long now = System.nanoTime();
        if (lastLoopStartNs != 0) {
            telemetry.addData("Loop time (ms)", "%.2f", (now - lastLoopStartNs) / 1_000_000.0);
        }
        lastLoopStartNs = now;
        BulkReadClock.update(hubs);
        try {
            if (!routineStopped) {
                if (usesParkDeadline() && !deadlineParking && routine != null && !routine.isFinished()
                        && !routine.isParking() && autoTimer.seconds() >= PARK_DEADLINE_SECONDS) {
                    startDeadlinePark();
                }
                try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Follower")) {
                    followerManager.update();
                }
                try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Routine")) {
                    if (routine != null && !routine.isFinished()) routine.update();
                }
                if (deadlineRampRaisePending && deadlineParkTimer.seconds() >= DEADLINE_PARK_RAMP_RAISE_SECONDS) {
                    raiseRampAfterDeadlinePark();
                }
                if (routine != null && executionMode() == AutoContext.Mode.PATH_TEST) {
                    updatePathTest(follower.pose(), routine);
                }
                if (routine != null && routine.isFinished()) {
                    boolean flash = FLASH_LIGHTS_AFTER_PARK && routine.hasParked()
                            && executionMode() == AutoContext.Mode.COMPETITION;
                    stopRoutine();
                    if (flash) {
                        parkedLights = robot == null ? Lights.ifConfigured(hardwareMap) : robot.outtake.lights;
                        parkLightStartNs = now;
                    }
                } else if (robot != null && !robotStopped) {
                    try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/RobotUpdate")) {
                        robot.update();
                    }
                }
                logPsiKitData();
            }
            if (parkedLights != null) {
                long colorStep = (now - parkLightStartNs) / PARK_LIGHT_COLOR_NANOS;
                parkedLights.setLights(colorStep % 2 == 0 ? Lights.GREEN : Lights.RED);
                parkedLights.update();
            }
            showTelemetry();
        } catch (RuntimeException failure) {
            stopAfterFailure(failure);
            throw failure;
        }
    }

    private void startDeadlinePark() {
        boolean rampDown = robot != null && !robotStopped && !robot.intake.ramp.isRampUp();
        routine.stopForDeadlinePark();
        stopRobot();
        follower.stop();
        deadlineParking = true;
        routine = new FinishWithParkRoutine(
                new AutoContext(config, follower, null, AutoContext.Mode.COMPETITION), new DoNothingRoutine());
        routine.start();
        deadlineRampRaisePending = rampDown;
        deadlineParkTimer.reset();
    }

    /** Raises the ramp the timed park left down. The Robot is stopped by then, so this writes the servos itself. */
    private void raiseRampAfterDeadlinePark() {
        deadlineRampRaisePending = false;
        if (robot == null) return;
        robot.intake.ramp.setRampUp();
        robot.intake.ramp.update();
    }

    /**
     * Pose, velocity, turret and aim for the rlog, with the same keys as MainTeleOp, so the same scripts work
     * on both. Only autos with @PsiKitAutoLog write an rlog; without it Logger isn't running and this skips.
     * PsiKit costs loop time (~6 ms of bulk reads it does anyway, plus ~8 ms logging in TeleOp, 2026-12-06).
     */
    private void logPsiKitData() {
        if (!Logger.isRunning()) return;
        Logger.recordOutput("Auto/Routine", config.selectionLabel());
        Logger.recordOutput("Auto/TimeS", autoTimer.seconds());
        Logger.recordOutput("Auto/DeadlineParking", deadlineParking);
        Logger.recordOutput("Auto/HiveDetectionEnabled", config.hiveDetectionEnabled);
        if (routine != null) {
            Logger.recordOutput("Auto/State", routine.state());
            // Which Hive check is running (empty when none) and whether the HuskyLens sees its target Cell's
            // tags this loop. The routine latches the first sighting, so one true frame is enough.
            AutoRoutine.HiveCheck check = routine.hiveCheck();
            Logger.recordOutput("Auto/HiveCheck", check == null ? "" : check.name());
            boolean seesTarget = false;
            if (check != null && robot != null) {
                StartSide side = check.targetSide(config.startSide);
                Logger.recordOutput("Auto/HiveCheckTargetSide", side.name());
                seesTarget = HuskyLensHiveTags.seesCell(robot.vision, config.alliance, side);
            }
            Logger.recordOutput("Auto/HiveCheckSeesTarget", seesTarget);
        }
        Pose pose = follower.pose();
        Logger.recordOutput("Robot/X", pose.x());
        Logger.recordOutput("Robot/Y", pose.y());
        Logger.recordOutput("Robot/HeadingDeg", Math.toDegrees(pose.heading()));
        Velocity velocity = follower.velocity();
        if (velocity != null) {
            Logger.recordOutput("Robot/Vx", velocity.vx);
            Logger.recordOutput("Robot/Vy", velocity.vy);
            Logger.recordOutput("Robot/Speed", Math.hypot(velocity.vx, velocity.vy));
            Logger.recordOutput("Robot/TurnRateDeg", Math.toDegrees(velocity.omega));
        }
        if (robot != null) {
            robot.outtake.logPsiKitData();
            robot.vision.logHuskyLens();
        }
    }

    private void stopAfterFailure(RuntimeException failure) {
        failed = true;
        FollowerManager.clearHandoff();
        try {
            stop();
        } catch (RuntimeException cleanupFailure) {
            // Keep the original failure visible even if cleanup also fails.
            if (cleanupFailure != failure) failure.addSuppressed(cleanupFailure);
        }
    }

    @Override public final void stop() {
        if (stopped) return;
        stopped = true;
        try {
            stopRoutine();
        } finally {
            if (parkedLights != null) {
                parkedLights.setLights(Lights.OFF);
                parkedLights.update();
                parkedLights = null;
            }
        }
    }

    private void stopRoutine() {
        if (routineStopped) return;
        routineStopped = true;
        try {
            // A park that ends (or a Stop) before the delay still leaves the ramp up, as stop() always did
            if (deadlineRampRaisePending) raiseRampAfterDeadlinePark();
            if (routine != null) routine.stop();
        } finally {
            try {
                stopRobot();
            } finally {
                try {
                    if (executionMode() == AutoContext.Mode.PATH_TEST) stopPathTest();
                } finally {
                    if (followerManager != null) followerManager.stop();
                }
            }
        }
        if (started && !failed && config.allowPoseHandoff && executionMode() == AutoContext.Mode.COMPETITION) {
            followerManager.handoffToTeleOp(config.alliance);
        }
    }

    private void stopRobot() {
        if (robot == null || robotStopped) return;
        robotStopped = true;
        robot.stop();
    }

    private void showTelemetry() {
        if (routine == null) {
            addSelectionTelemetry();
            telemetry.update();
            return;
        }
        telemetry.addData("SELECTED AUTO", config.selectionLabel());
        telemetry.addData("Mode", executionMode());
        telemetry.addData("State", deadlineParking ? "Deadline park | " + routine.state() : routine.state());
        telemetry.addData("Result", routine.result());
        if (robot != null) {
            telemetry.addData("Intake", "%s (%d balls)",
                    robot.intake.getMode(), robot.intake.spinner.getBallCount());
        }
        telemetry.addData("Elapsed (s)", autoTimer.seconds());
        Pose pose = follower.pose();
        telemetry.addData("Pose (in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
