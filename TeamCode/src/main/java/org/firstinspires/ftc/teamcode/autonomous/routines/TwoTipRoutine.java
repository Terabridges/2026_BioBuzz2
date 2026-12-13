package org.firstinspires.ftc.teamcode.autonomous.routines;

import android.annotation.SuppressLint;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.sfdev.assembly.state.StateMachine;
import com.sfdev.assembly.state.StateMachineBuilder;
import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.actions.CollectAction;
import org.firstinspires.ftc.teamcode.actions.ShootAction;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.paths.ParkPaths;
import org.firstinspires.ftc.teamcode.autonomous.paths.StallProtectedPathAction;
import org.firstinspires.ftc.teamcode.autonomous.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.utility.visionUtility.HuskyLensHiveTags;

/** Unified Two Tip route handling both Close (Audience) and Far (Rear) start sides. */
public final class TwoTipRoutine implements AutoRoutine {
    private static final double COLLECTION_TIMEOUT_SECONDS = 2.25;
    static final double FLOWER_RECOVERY_INTAKE_SECONDS = 0.6; // also Three Tip's side Flower
    static final double RAMP_LOWER_SECONDS = 0.2; // also Three Tip's side Flower
    private static final double SIDE_FLOWER_LINEUP_TOLERANCE = 8.0;
    // Both Hive checks start their wait only once the robot has settled at the check spot (2026-12-10): on 12-10
    // 19:07 the path ended with the robot still moving at 10.6 in/s; it took 0.6 s to stop, the 1 s ran out
    // after only 0.4 s of steady looking, and the tag showed up 0.2 s later. Settled = robot under
    // HIVE_CHECK_SETTLED_SPEED and real turret within HIVE_CHECK_SETTLED_TURRET_DEG of its target, or
    // HIVE_CHECK_MAX_SETTLE_SECONDS after the path ends, whichever comes first.
    private static final double HIVE_CHECK_SETTLED_SPEED = 1.0;
    private static final double HIVE_CHECK_SETTLED_TURRET_DEG = 2.0;
    private static final double HIVE_CHECK_MAX_SETTLE_SECONDS = 1.0;
    // Garden Hive check: wait this long at the side check spot (TwoTipPaths.gardenHiveCheckPose) for a tag
    // 1 s since 2026-12-10 (the 18:51 side-spot check saw the tag 0.39 s after arriving)
    private static final int GARDEN_HIVE_WAIT_SECONDS = 1;
    // Starting-side Hive check after the Side Flower (Two Tip Plus): wait this long at the check pose for a tag.
    // 1 s (briefly 2 s on 2026-12-10).
    private static final int START_SIDE_HIVE_WAIT_SECONDS = 1;

    private enum State {
        WAIT_FOR_HIVE("Waiting for hive tip"),
        SHOOT_PRELOAD("Shoot preload"),

        // Close Route Specific States
        TO_GARDEN("1/5 Start to Garden"),
        CROSS_TO_GARDEN_SHOT("Drive Garden collection to opposite-side shot"),
        CHECK_GARDEN_HIVE("Check opposite-side Hive tags after Garden"),
        SELECT_GARDEN_SHOT("Select Garden shooting pose"),
        DRIVE_TO_OPPOSITE_GARDEN_SHOT("Drive from Hive check to opposite-side Garden shot"),
        DRIVE_GARDEN_TO_START_SIDE_SHOT("Drive back to start-side Garden shot"),
        SHOOT_GARDEN("Shoot Garden collection"),
        CROSS_TO_REAR_FLOWER("Cross to rear Flower after Garden shot"),
        TURN_TO_FLOWER("3/5 Turn toward rear Flower"),
        LOWER_RAMP("Lower ramp for rear Flower"),

        // Shared / Far States
        TO_FLOWER_INTAKE("Approach rear Flower"),
        CHECK_REAR_FLOWER_LOAD("Check end-wall Flower load"),
        BACK_UP_FOR_REAR_FLOWER_SHOT("Back up before end-wall Flower shot"),
        COLLECT_AFTER_REAR_FLOWER_BACKUP("Keep intaking after end-wall Flower backup"),
        SHOOT_FLOWER("Shoot rear Flower collection"),
        TO_SIDE_FLOWER("Drive to side Flower lineup"),
        LOWER_SIDE_RAMP("Lower ramp for side Flower"),
        APPROACH_SIDE_FLOWER("Approach side Flower and collect"),
        CHECK_SIDE_FLOWER_LOAD("Check side Flower load"),
        BACK_UP_FROM_SIDE_FLOWER("Back up from side Flower"),
        COLLECT_AFTER_SIDE_FLOWER_BACKUP("Keep intaking after side Flower backup"),
        CHECK_START_SIDE_HIVE("Check starting-side Hive tags"),
        RETURN_FROM_SIDE_FLOWER("Return to Hive shooting pose"),
        SHOOT_SIDE_FLOWER("Shoot side Flower collection"),
        TO_PARK("Drive to Park"),
        DONE("");

        final String label;
        State(String label) { this.label = label; }
    }

    private final AutoContext context;
    private final boolean pathTest;
    private final boolean waitForHive;
    private final boolean isClose;
    private final TurretAim.Cell initialCell;

    private final StallProtectedPathAction flowerApproach;
    private final StallProtectedPathAction gardenApproach;
    private StallProtectedPathAction sideFlowerApproach;

    private final Action preloadShot;
    private final Action shoot;
    private final Action sideFlowerShot;
    private final Action flowerCollect;
    private final Action gardenCollect;
    private final ElapsedTime collectionTimer = new ElapsedTime();
    private final ElapsedTime waitTimer = new ElapsedTime();
    private final ElapsedTime rampTimer = new ElapsedTime();
    private final ElapsedTime hiveCheckWaitTimer = new ElapsedTime();
    private final FlowerRamp flowerRamp;
    private final PickupMovement pickupMovement;
    private final StateMachine machine;
    private boolean previousAdvance;
    private boolean advancePressed;
    private boolean waitingForAdvance;
    private boolean rearFlowerRecovered;
    private State timedOutShot;
    private boolean sideFlowerLineupMissed;
    private double sideFlowerLineupError;
    private Pose sideFlowerHiveCheckTarget;
    private boolean hiveCheckTagSeen;
    private boolean hiveCheckPathFinished;
    private boolean hiveCheckSettled;
    private boolean gardenShotOnOppositeSide;
    // Two Tip Plus runs the Starting-side Hive check after the Side Flower only when the Garden check saw the tip.
    // After no tip the Garden shot went back to the start side; that retry costs enough time that the final Side
    // Flower pickup ran out of auto (2026-12-09), so it skips the check and shoots on the opposite side.
    private boolean runStartSideHiveCheck;
    private Result result = Result.READY;

    private boolean isHiveTipped = false;

    public TwoTipRoutine(AutoContext context) {
        this(context, false);
    }

    public TwoTipRoutine(AutoContext context, boolean collectSideFlower) {
        this.context = context;
        flowerRamp = new FlowerRamp(context);
        pickupMovement = new PickupMovement(context);
        this.waitForHive = context.config.hasHiveWait();
        this.pathTest = context.mode == AutoContext.Mode.PATH_TEST;
        this.isClose = context.config.redRouteSide() == StartSide.AUDIENCE;
        if (collectSideFlower && !isClose) {
            throw new IllegalArgumentException("Two Tip Plus extends the Red Audience reference route");
        }

        initialCell = context.config.startSide == StartSide.AUDIENCE ? TurretAim.Cell.CLOSE : TurretAim.Cell.FAR;

        TwoTipPaths paths = new TwoTipPaths(context.config.startPose, context.config.alliance);

        // Map paths based on start side
        if (isClose) {
            gardenApproach = new StallProtectedPathAction(context.follower, paths.startToGarden);
            flowerApproach = new StallProtectedPathAction(context.follower, paths.rearFlowerApproach);
        } else {
            gardenApproach = null; // Garden is skipped on the Far route
            flowerApproach = new StallProtectedPathAction(context.follower, paths.farPreloadToRearFlower);
        }

        preloadShot = context.mechanismAction(robot -> ShootAction.preload(robot.outtake, robot.intake, () -> true, 5.0));
        shoot = context.mechanismAction(robot -> ShootAction.afterPath(robot.outtake, robot.intake,
                5.0, false, () -> !rearFlowerRecovered));
        sideFlowerShot = collectSideFlower ? context.mechanismAction(robot ->
                ShootAction.afterPath(robot.outtake, robot.intake, 5.0, true)) : null;
        flowerCollect = context.mechanismAction(robot ->
                CollectAction.forFlower(robot.intake, COLLECTION_TIMEOUT_SECONDS,
                        CollectAction.FULL_CONFIRM_SECONDS));
        gardenCollect = context.mechanismAction(robot ->
                CollectAction.forGarden(robot.intake, COLLECTION_TIMEOUT_SECONDS,
                        CollectAction.FULL_CONFIRM_SECONDS));
        machine = buildMachine();
    }

    private StateMachine buildMachine() {
        Follower follower = context.follower;
        Pose turnTarget = FieldPoses.forAlliance(FieldPoses.TwoTip.REAR_FLOWER_FACING_WALL, context.config.alliance);
        Pose sideFlowerLineup = TwoTipPaths.sideFlowerLineup(context.config.alliance);
        boolean detectHive = context.config.hiveDetectionEnabled;
        return new StateMachineBuilder()
                .state(State.WAIT_FOR_HIVE)
                .transition(() -> !waitForHive || isHiveTipped
                                || waitTimer.seconds() >= context.config.maxHiveWaitSeconds || (pathTest && advancePressed),
                        State.SHOOT_PRELOAD, () -> {
                            context.runMechanism(robot -> robot.outtake.enableShooting(context.config.alliance, initialCell));
                            preloadShot.start();
                        })

                .state(State.SHOOT_PRELOAD)
                .loop(preloadShot::update)
                // BRANCH: Close goes to Garden. Far skips directly to the Flower.
                .transition(() -> canAdvanceAfterShot(preloadShot, !pathTest || advancePressed),
                        isClose ? State.TO_GARDEN : State.LOWER_RAMP,
                        () -> {
                            recordShotTimeout(preloadShot, State.SHOOT_PRELOAD);
                            if (isClose) {
                                context.runMechanism(robot -> robot.intake.collect());
                                gardenApproach.start();
                            } else {
                                prepareFlowerGrab();
                            }
                })

                // ==========================================
                // Close Route Specific States
                // ==========================================
                .state(State.TO_GARDEN)
                .loop(() -> { if (isClose) gardenApproach.update(); })
                .transition(() -> isClose && canLeaveIntakePath(gardenApproach.result() == Action.Result.SUCCEEDED
                        || gardenApproach.result() == Action.Result.TIMED_OUT, gardenCollect,
                        PickupMovement.Location.GARDEN),
                        detectHive ? State.CHECK_GARDEN_HIVE : State.CROSS_TO_GARDEN_SHOT, () -> {
                            if (detectHive) {
                                Pose check = TwoTipPaths.gardenHiveCheckPose(
                                        context.config.alliance, context.config.startSide);
                                startHiveCheck(initialCell.opposite(), TwoTipPaths.toRearFlowerLineup(
                                        follower.pose(), context.config.alliance, check));
                            } else {
                                gardenShotOnOppositeSide = true;
                                driveToOppositeSideShot();
                            }
                        })
                .state(State.CROSS_TO_GARDEN_SHOT)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_GARDEN, shoot::start)
                .state(State.CHECK_GARDEN_HIVE)
                .transition(() -> !follower.isBusy()
                                && canLeaveHiveCheck(context.config.startSide.opposite(), GARDEN_HIVE_WAIT_SECONDS),
                        State.SELECT_GARDEN_SHOT, () -> {
                            gardenShotOnOppositeSide = hiveCheckTagSeen || pathTest;
                            runStartSideHiveCheck = hiveCheckTagSeen;
                        })
                .state(State.SELECT_GARDEN_SHOT)
                // Old check spot (TwoTipPaths.gardenHiveCheckFromSide false) is the shot spot: shoot right there
                .transition(() -> gardenShotOnOppositeSide && !TwoTipPaths.gardenHiveCheckFromSide,
                        State.SHOOT_GARDEN, shoot::start)
                .transition(() -> gardenShotOnOppositeSide, State.DRIVE_TO_OPPOSITE_GARDEN_SHOT,
                        () -> follower.follow(TwoTipPaths.hiveCheckToGardenShot(follower.pose(),
                                TwoTipPaths.gardenOppositeShotPose(context.config.alliance, context.config.startSide))))
                .transition(() -> true, State.DRIVE_GARDEN_TO_START_SIDE_SHOT, () -> {
                    context.runMechanism(robot -> robot.outtake.setTargetCell(initialCell));
                    follower.follow(TwoTipPaths.gardenHiveCheckToStartSideShot(
                            follower.pose(), context.config.startPose, context.config.alliance));
                })
                .state(State.DRIVE_TO_OPPOSITE_GARDEN_SHOT)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_GARDEN, shoot::start)
                .state(State.DRIVE_GARDEN_TO_START_SIDE_SHOT)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_GARDEN, shoot::start)
                .state(State.SHOOT_GARDEN)
                .loop(shoot::update)
                .transition(() -> !gardenShotOnOppositeSide && canAdvanceAfterShot(shoot, true),
                        State.CROSS_TO_REAR_FLOWER, () -> {
                            recordShotTimeout(shoot, State.SHOOT_GARDEN);
                            // Arrive already facing the Flower, so TURN_TO_FLOWER has nothing left to turn
                            context.runMechanism(robot -> robot.outtake.setTargetCell(initialCell.opposite()));
                            follower.follow(TwoTipPaths.toRearFlowerFacingFlower(
                                    follower.pose(), context.config.alliance));
                        })
                .transition(() -> canAdvanceAfterShot(shoot, true), State.TURN_TO_FLOWER, () -> {
                    recordShotTimeout(shoot, State.SHOOT_GARDEN);
                    follower.hold(turnTarget);
                })
                .state(State.CROSS_TO_REAR_FLOWER)
                .transition(this::canAdvanceAfterDrive, State.TURN_TO_FLOWER, () -> follower.hold(turnTarget))
                .state(State.TURN_TO_FLOWER)
                .transition(() -> canAdvanceAfter(atTurnTarget(follower.pose(), turnTarget)),
                        State.LOWER_RAMP, this::prepareFlowerGrab)
                .state(State.LOWER_RAMP)
                .transition(this::rampReady, State.TO_FLOWER_INTAKE, flowerApproach::start)

                // ==========================================
                // Shared States (Far joins back in here)
                // ==========================================
                .state(State.TO_FLOWER_INTAKE)
                .loop(flowerApproach::update)
                .transition(() -> canFinishFlowerGrab(flowerApproach),
                        isClose ? State.CHECK_REAR_FLOWER_LOAD : State.SHOOT_FLOWER, () -> {
                            if (!isClose) {
                                shoot.start();
                            } else if (flowerCollect.result() == Action.Result.TIMED_OUT) {
                                context.runMechanism(robot -> robot.intake.collect());
                            }
                        })
                .state(State.CHECK_REAR_FLOWER_LOAD)
                .transition(this::needsFlowerRecovery,
                        State.BACK_UP_FOR_REAR_FLOWER_SHOT,
                        () -> follower.follow(TwoTipPaths.backUpForFlowerShot(follower.pose())))
                .transition(() -> true, State.SHOOT_FLOWER, this::startRearFlowerShot)
                .state(State.BACK_UP_FOR_REAR_FLOWER_SHOT)
                .transition(this::canAdvanceAfterDrive, State.COLLECT_AFTER_REAR_FLOWER_BACKUP,
                        collectionTimer::reset)
                .state(State.COLLECT_AFTER_REAR_FLOWER_BACKUP)
                .transition(this::flowerRecoveryIntakeDone,
                        State.SHOOT_FLOWER, () -> {
                            rearFlowerRecovered = true;
                            startRearFlowerShot();
                        })
                .state(State.SHOOT_FLOWER)
                .loop(shoot::update)
                .transition(() -> canAdvanceAfterShot(shoot, sideFlowerShot == null || !pathTest || advancePressed),
                        sideFlowerShot == null ? State.TO_PARK : State.TO_SIDE_FLOWER,
                        () -> {
                            recordShotTimeout(shoot, State.SHOOT_FLOWER);
                            flowerRamp.scheduleRaise();
                        })

                .state(State.TO_SIDE_FLOWER)
                .onEnter(() -> {
                    context.runMechanism(robot -> robot.intake.collect());
                    follower.follow(TwoTipPaths.rearFlowerToSideFlowerLineup(
                            follower.pose(), context.config.alliance));
                })
                .transition(() -> !follower.isBusy()
                                && follower.pose().distance(sideFlowerLineup) > SIDE_FLOWER_LINEUP_TOLERANCE,
                        State.TO_PARK, () -> {
                            sideFlowerLineupMissed = true;
                            sideFlowerLineupError = follower.pose().distance(sideFlowerLineup);
                            context.runMechanism(robot -> robot.intake.stopCollecting());
                        })
                .transition(this::canAdvanceAfterDrive, State.LOWER_SIDE_RAMP, this::prepareFlowerGrab)
                .state(State.LOWER_SIDE_RAMP)
                .transition(this::rampReady, State.APPROACH_SIDE_FLOWER, () -> {
                    sideFlowerApproach = new StallProtectedPathAction(follower,
                            TwoTipPaths.sideFlowerApproach(follower.pose(), context.config.alliance));
                    sideFlowerApproach.start();
                })
                .state(State.APPROACH_SIDE_FLOWER)
                .loop(() -> sideFlowerApproach.update())
                .transition(() -> canFinishFlowerGrab(sideFlowerApproach), State.CHECK_SIDE_FLOWER_LOAD,
                        () -> {
                            if (detectHive) {
                                sideFlowerHiveCheckTarget = TwoTipPaths.sideFlowerHiveCheckPose(
                                        follower.pose(), context.config.alliance);
                            }
                            if (flowerCollect.result() == Action.Result.TIMED_OUT) {
                                context.runMechanism(robot -> robot.intake.collect());
                            }
                        })
                .state(State.CHECK_SIDE_FLOWER_LOAD)
                // The ramp stays down through the 2 in. backup and recovery pickup; departSideFlower raises it
                .transition(this::needsFlowerRecovery, State.BACK_UP_FROM_SIDE_FLOWER,
                        () -> follower.follow(TwoTipPaths.backUpForFlowerShot(follower.pose())))
                .transition(this::checksStartSideHive, State.CHECK_START_SIDE_HIVE, this::departSideFlower)
                .transition(() -> true, State.RETURN_FROM_SIDE_FLOWER, this::departSideFlower)
                .state(State.BACK_UP_FROM_SIDE_FLOWER)
                .transition(this::canAdvanceAfterDrive, State.COLLECT_AFTER_SIDE_FLOWER_BACKUP,
                        collectionTimer::reset)
                .state(State.COLLECT_AFTER_SIDE_FLOWER_BACKUP)
                .transition(() -> flowerRecoveryIntakeDone() && checksStartSideHive(),
                        State.CHECK_START_SIDE_HIVE, this::departSideFlower)
                .transition(this::flowerRecoveryIntakeDone, State.RETURN_FROM_SIDE_FLOWER, this::departSideFlower)
                .state(State.CHECK_START_SIDE_HIVE)
                .transition(() -> canLeaveHiveCheck(context.config.startSide, START_SIDE_HIVE_WAIT_SECONDS),
                        State.RETURN_FROM_SIDE_FLOWER, () -> {
                    if (hiveCheckTagSeen) {
                        follower.follow(TwoTipPaths.sideFlowerCheckToStartSideShot(
                                follower.pose(), context.config.startPose, context.config.alliance));
                    } else {
                        driveToOppositeSideShot();
                    }
                })
                .state(State.RETURN_FROM_SIDE_FLOWER)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_SIDE_FLOWER, () -> {
                    context.runMechanism(robot -> robot.intake.stopCollecting());
                    sideFlowerShot.start();
                })
                .state(State.SHOOT_SIDE_FLOWER)
                .loop(() -> sideFlowerShot.update())
                .transition(() -> canAdvanceAfterShot(sideFlowerShot, !pathTest || advancePressed),
                        State.TO_PARK, () -> recordShotTimeout(sideFlowerShot, State.SHOOT_SIDE_FLOWER))

                .state(State.TO_PARK)
                .onEnter(() -> ParkPaths.followFromCurrentPose(follower, context.config.alliance,
                        context.config.parkSpot))
                .transition(() -> !follower.isBusy() && !flowerRamp.isRaisePending(), State.DONE)
                .state(State.DONE)
                .build();
    }

    private boolean canAdvanceAfterShot(Action shot, boolean advanceOnSuccess) {
        return shot.result() == Action.Result.TIMED_OUT
                || (advanceOnSuccess && shot.result() == Action.Result.SUCCEEDED);
    }

    private void recordShotTimeout(Action shot, State shotState) {
        if (shot.result() == Action.Result.TIMED_OUT) timedOutShot = shotState;
    }

    private void startRearFlowerShot() {
        context.runMechanism(robot -> robot.intake.stopCollecting());
        shoot.start();
    }

    private void prepareFlowerGrab() {
        flowerRamp.lower();
        context.runMechanism(robot -> robot.intake.collect());
        rampTimer.reset();
    }

    private boolean rampReady() { return pathTest || rampTimer.seconds() >= RAMP_LOWER_SECONDS; }

    private boolean needsFlowerRecovery() {
        return flowerCollect.result() == Action.Result.TIMED_OUT
                && context.testMechanism(robot -> !robot.intake.spinner.isFull());
    }

    private boolean flowerRecoveryIntakeDone() {
        return collectionTimer.seconds() >= FLOWER_RECOVERY_INTAKE_SECONDS;
    }

    private boolean checksStartSideHive() {
        // Path Test still drives the check so its path can be seen
        return context.config.hiveDetectionEnabled && (runStartSideHiveCheck || pathTest);
    }

    private void departSideFlower() {
        if (checksStartSideHive()) {
            Pose check = TwoTipPaths.startingSideHiveCheckPose(sideFlowerHiveCheckTarget,
                    context.config.alliance, context.config.startSide);
            startHiveCheck(initialCell, TwoTipPaths.sideFlowerToHiveCheck(context.follower.pose(), check));
        } else {
            driveToOppositeSideShot();
        }
        // Ramp up 40% of the way along the path just started (the 0.5 s raise hit the side Flower)
        flowerRamp.scheduleRaiseAtCompletion(FlowerRamp.SIDE_FLOWER_RAISE_COMPLETION);
    }

    private void driveToOppositeSideShot() {
        context.runMechanism(robot -> robot.outtake.setTargetCell(initialCell.opposite()));
        context.follower.follow(TwoTipPaths.toRearFlowerLineup(context.follower.pose(), context.config.alliance));
    }

    private void startHiveCheck(TurretAim.Cell cell, Path path) {
        hiveCheckTagSeen = false;
        hiveCheckPathFinished = false;
        context.runMechanism(robot -> robot.outtake.setTargetCell(cell));
        context.follower.follow(path);
    }

    @Override public HiveCheck hiveCheck() {
        if (result != Result.RUNNING) return null;
        switch ((State) machine.getState()) {
            case WAIT_FOR_HIVE: return waitForHive ? HiveCheck.WAIT_FOR_HIVE : null;
            case CHECK_GARDEN_HIVE: return HiveCheck.CHECK_GARDEN_HIVE;
            case CHECK_START_SIDE_HIVE: return HiveCheck.CHECK_START_SIDE_HIVE;
            default: return null;
        }
    }

    private boolean canLeaveHiveCheck(StartSide cellSide, int timeoutSeconds) {
        // Path Test uses the normal Garden shot and the opposite-side shot after Side Flower.
        if (pathTest) return canAdvanceAfterDrive();
        if (!hiveCheckTagSeen) {
            hiveCheckTagSeen = context.testMechanism(robot -> HuskyLensHiveTags.seesCell(
                    robot.vision, context.config.alliance, cellSide));
        }

        if (context.follower.isBusy()) return false;
        if (!hiveCheckPathFinished) {
            hiveCheckPathFinished = true;
            hiveCheckSettled = false;
            hiveCheckWaitTimer.reset();
        }
        if (hiveCheckTagSeen) return true;
        if (!hiveCheckSettled) {
            if (!settledForHiveCheck() && hiveCheckWaitTimer.seconds() < HIVE_CHECK_MAX_SETTLE_SECONDS) return false;
            hiveCheckSettled = true;
            hiveCheckWaitTimer.reset();
        }
        return hiveCheckWaitTimer.seconds() >= timeoutSeconds;
    }

    private boolean settledForHiveCheck() {
        Velocity velocity = context.follower.velocity();
        double speed = velocity == null ? 0 : Math.hypot(velocity.vx, velocity.vy);
        return speed < HIVE_CHECK_SETTLED_SPEED && context.testMechanism(
                robot -> robot.outtake.isTurretSettledOnTarget(HIVE_CHECK_SETTLED_TURRET_DEG));
    }

    private boolean canFinishFlowerGrab(StallProtectedPathAction approach) {
        // Wall contact can end the drive early. Keep collecting from the actual stopped pose.
        Action.Result approachResult = approach.result();
        return canLeaveIntakePath(approachResult == Action.Result.SUCCEEDED
                        || approachResult == Action.Result.TIMED_OUT,
                flowerCollect, PickupMovement.Location.FLOWER);
    }

    private boolean canLeaveIntakePath(boolean pathFinished, Action collect, PickupMovement.Location location) {
        return pathTest ? canAdvanceAfter(pathFinished) : pickupMovement.canLeave(pathFinished, collect, location);
    }

    private boolean canAdvanceAfterDrive() {
        return canAdvanceAfter(!context.follower.isBusy());
    }

    private boolean canAdvanceAfter(boolean movementFinished) {
        if (!pathTest) return movementFinished;
        if (waitingForAdvance) {
            if (!advancePressed) return false;
            waitingForAdvance = false;
            return true;
        }
        if (movementFinished) {
            context.follower.stop();
            waitingForAdvance = true;
        }
        return false;
    }

    private static boolean atTurnTarget(Pose current, Pose target) {
        double error = Math.IEEEremainder(current.heading() - target.heading(), 2 * Math.PI);
        return current.distance(target) <= 1.5 && Math.abs(error) <= Math.toRadians(5);
    }

    @Override public void start() {
        previousAdvance = context.pathTestAdvanceDown();
        advancePressed = false;
        waitingForAdvance = false;
        rearFlowerRecovered = false;
        timedOutShot = null;
        sideFlowerLineupMissed = false;
        gardenShotOnOppositeSide = false;
        runStartSideHiveCheck = false;
        result = Result.RUNNING;

        flowerRamp.raise();
        waitTimer.reset();
        machine.setState(State.WAIT_FOR_HIVE);
        machine.start();
        machine.update();
    }

    @Override public void update() {
        if (result != Result.RUNNING) return;
        flowerRamp.update();

        boolean pressed = context.pathTestAdvanceDown();
        advancePressed = pressed && !previousAdvance;
        previousAdvance = pressed;

        if (waitForHive && machine.getState() == State.WAIT_FOR_HIVE) {
            context.runMechanism(robot -> isHiveTipped = robot.vision.hasHuskyLensTag());
        }

        machine.update();
        if (machine.getState() == State.DONE) {
            machine.stop();
            result = timedOutShot != null || sideFlowerLineupMissed ? Result.TIMED_OUT : Result.SUCCEEDED;
        }
    }

    @Override public void stop() {
        stopActions();
        if (!isFinished()) {
            flowerRamp.raise();
            result = Result.CANCELLED;
        }
    }

    /** Leaves the ramp as it is; BaseAutoOpMode raises it once the park drive has left the Flower. */
    @Override public void stopForDeadlinePark() {
        stopActions();
        if (!isFinished()) result = Result.CANCELLED;
    }

    private void stopActions() {
        machine.stop();
        pickupMovement.stop();
        preloadShot.stop();
        shoot.stop();
        if (sideFlowerShot != null) sideFlowerShot.stop();
        gardenCollect.stop();
        flowerCollect.stop();
        if (flowerApproach != null) flowerApproach.stop();
        if (gardenApproach != null) gardenApproach.stop();
        if (sideFlowerApproach != null) sideFlowerApproach.stop();
    }

    @Override public Result result() { return result; }
    @Override public boolean isParking() { return machine.getState() == State.TO_PARK; }
    @Override public boolean hasParked() { return machine.getState() == State.DONE; }

    @SuppressLint("DefaultLocale")
    @Override public String state() {
        if (sideFlowerLineupMissed) return String.format("%s | Side Flower lineup out of reach (%.1f in off)",
                isFinished() ? "Parked" : "Parking", sideFlowerLineupError);
        if (result == Result.TIMED_OUT) return "Parked | Timed out: " + timedOutShot.label;
        if (result != Result.RUNNING) return result.name();
        State current = (State) machine.getState();
        if (current == State.TO_PARK && timedOutShot != null) {
            return "Parking | Timed out: " + timedOutShot.label;
        }

        if (current == State.WAIT_FOR_HIVE) {
            if (!waitForHive) return "Skipping hive wait";
            if (pathTest) return "Press A to skip hive wait";
            return String.format("Waiting for hive tip (%.1fs elapsed)", waitTimer.seconds());
        }
        String pickupActivity = pickupMovement.activity();
        if (pickupActivity != null) {
            String location = current == State.TO_GARDEN ? "Garden"
                    : current == State.APPROACH_SIDE_FLOWER ? "Side Flower" : "Rear Flower";
            return pickupActivity + " at " + location;
        }

        if (pathTest && current == State.SHOOT_PRELOAD) {
            return "Press A for " + (isClose ? State.TO_GARDEN.label : State.TO_FLOWER_INTAKE.label);
        }
        if (pathTest && current == State.SHOOT_FLOWER && sideFlowerShot != null) {
            return "Press A for Side Flower";
        }
        if (pathTest && current == State.SHOOT_SIDE_FLOWER) return "Press A to Park";

        if (waitingForAdvance) return "Press A to advance | Finished " + current.label;
        if (current == State.CHECK_GARDEN_HIVE && !hiveCheckPathFinished && context.follower.isBusy()) {
            return "Driving to Garden Hive check spot";
        }
        if ((current == State.CHECK_START_SIDE_HIVE || current == State.CHECK_GARDEN_HIVE) && hiveCheckPathFinished
                && !hiveCheckSettled) {
            return String.format("%s | settling (%.1fs)", current.label, hiveCheckWaitTimer.seconds());
        }
        if ((current == State.CHECK_START_SIDE_HIVE || current == State.CHECK_GARDEN_HIVE) && hiveCheckPathFinished) {
            int timeoutSeconds = current == State.CHECK_GARDEN_HIVE
                    ? GARDEN_HIVE_WAIT_SECONDS : START_SIDE_HIVE_WAIT_SECONDS;
            return String.format("%s (%.1f / %ds)", current.label,
                    hiveCheckWaitTimer.seconds(), timeoutSeconds);
        }
        if (context.config.hiveDetectionEnabled
                && (current == State.RETURN_FROM_SIDE_FLOWER || current == State.SHOOT_SIDE_FLOWER)) {
            if (!checksStartSideHive()) return current.label + " | Hive check skipped (Garden shot retried start side)";
            return current.label + (hiveCheckTagSeen ? " | Starting-side Hive tag seen" : " | No starting-side Hive tag");
        }
        return "Running " + current.label;
    }
}
