package org.firstinspires.ftc.teamcode.autonomous.routines;

import android.annotation.SuppressLint;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.sfdev.assembly.state.StateMachine;
import com.sfdev.assembly.state.StateMachineBuilder;
import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.actions.CollectAction;
import org.firstinspires.ftc.teamcode.actions.ShootAction;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.paths.ParkPaths;
import org.firstinspires.ftc.teamcode.autonomous.paths.StallProtectedPathAction;
import org.firstinspires.ftc.teamcode.autonomous.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;
import org.firstinspires.ftc.teamcode.utility.visionUtility.HuskyLensHiveTags;

/** Unified Two Tip route handling both Close (Audience) and Far (Rear) start sides. */
public final class TwoTipRoutine implements AutoRoutine {
    private static final double GARDEN_WAIT_SECONDS = 0.75;
    private static final double GARDEN_SHIMMY_SECONDS = 1.5;
    private static final double FLOWER_WAIT_SECONDS = 1.0;
    private static final double FLOWER_SHIMMY_SECONDS = 1.25;
    private static final double FLOWER_RECOVERY_INTAKE_SECONDS = 0.6;
    private static final double SHIMMY_STEP_SECONDS = 0.25;
    private static final double GARDEN_SHIMMY_SIDE_INCHES = 2.0;
    private static final double FLOWER_SHIMMY_SIDE_INCHES = 1.0;
    private static final double SHIMMY_EXTRA_BACKUP_INCHES = 2.0;
    private static final double RAMP_LOWER_SECONDS = 0.2;
    private static final double SIDE_FLOWER_LINEUP_TOLERANCE = 8.0;
    private static final int GARDEN_HIVE_WAIT_SECONDS = 2;

    private enum State {
        WAIT_FOR_HIVE("Waiting for hive tip"),
        SHOOT_PRELOAD("Shoot preload"),

        // Close Route Specific States
        TO_GARDEN("1/5 Start to Garden"),
        CROSS_TO_GARDEN_SHOT("Drive Garden collection to opposite-side shot"),
        CHECK_GARDEN_HIVE("Check opposite-side Hive tags after Garden"),
        SELECT_GARDEN_SHOT("Select Garden shooting pose"),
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
    private Pose shimmyCenter;
    private int lastShimmyStep;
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
    private boolean gardenShotOnOppositeSide;
    private Result result = Result.READY;

    private boolean isHiveTipped = false;

    public TwoTipRoutine(AutoContext context) {
        this(context, false);
    }

    public TwoTipRoutine(AutoContext context, boolean collectSideFlower) {
        this.context = context;
        flowerRamp = new FlowerRamp(context);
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
                CollectAction.forFlower(robot.intake, FLOWER_WAIT_SECONDS + FLOWER_SHIMMY_SECONDS, 0.15));
        gardenCollect = context.mechanismAction(robot ->
                new CollectAction(robot.intake, Spinner.MAX_BALLS, GARDEN_WAIT_SECONDS + GARDEN_SHIMMY_SECONDS, 0.15));
        machine = buildMachine();
    }

    private StateMachine buildMachine() {
        Follower follower = context.follower;
        Pose turnTarget = FieldPoses.forAlliance(FieldPoses.TwoTip.REAR_FLOWER_FACING_WALL, context.config.alliance);
        Pose sideFlowerLineup = TwoTipPaths.sideFlowerLineup(context.config.alliance);
        boolean detectHive = context.config.hiveDetectionEnabled;
        State sideFlowerDeparture = detectHive ? State.CHECK_START_SIDE_HIVE : State.RETURN_FROM_SIDE_FLOWER;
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
                        GARDEN_WAIT_SECONDS, GARDEN_SHIMMY_SIDE_INCHES),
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
                        State.SELECT_GARDEN_SHOT, () -> gardenShotOnOppositeSide = hiveCheckTagSeen || pathTest)
                .state(State.SELECT_GARDEN_SHOT)
                .transition(() -> gardenShotOnOppositeSide, State.SHOOT_GARDEN, shoot::start)
                .transition(() -> true, State.DRIVE_GARDEN_TO_START_SIDE_SHOT, () -> {
                    context.runMechanism(robot -> robot.outtake.setTargetCell(initialCell));
                    follower.follow(TwoTipPaths.rearFlowerLineupToStartSideShot(
                            follower.pose(), context.config.startPose, context.config.alliance));
                })
                .state(State.DRIVE_GARDEN_TO_START_SIDE_SHOT)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_GARDEN, shoot::start)
                .state(State.SHOOT_GARDEN)
                .loop(shoot::update)
                .transition(() -> !gardenShotOnOppositeSide && canAdvanceAfterShot(shoot, true),
                        State.CROSS_TO_REAR_FLOWER, () -> {
                            recordShotTimeout(shoot, State.SHOOT_GARDEN);
                            driveToOppositeSideShot();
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
                .transition(this::needsFlowerRecovery, State.BACK_UP_FROM_SIDE_FLOWER, () -> {
                    flowerRamp.scheduleRaise();
                    follower.follow(TwoTipPaths.backUpForFlowerShot(follower.pose()));
                })
                .transition(() -> true, sideFlowerDeparture, () -> {
                    flowerRamp.scheduleRaise();
                    departSideFlower();
                })
                .state(State.BACK_UP_FROM_SIDE_FLOWER)
                .transition(this::canAdvanceAfterDrive, State.COLLECT_AFTER_SIDE_FLOWER_BACKUP,
                        collectionTimer::reset)
                .state(State.COLLECT_AFTER_SIDE_FLOWER_BACKUP)
                .transition(this::flowerRecoveryIntakeDone, sideFlowerDeparture, this::departSideFlower)
                .state(State.CHECK_START_SIDE_HIVE)
                .transition(() -> canLeaveHiveCheck(context.config.startSide, AutoConfig.DEFAULT_HIVE_WAIT_SECONDS),
                        State.RETURN_FROM_SIDE_FLOWER, () -> {
                    if (hiveCheckTagSeen) {
                        follower.follow(TwoTipPaths.hiveCheckToStartSideShot(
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

    private void departSideFlower() {
        if (context.config.hiveDetectionEnabled) {
            Pose check = TwoTipPaths.startingSideHiveCheckPose(sideFlowerHiveCheckTarget,
                    context.config.alliance, context.config.startSide);
            startHiveCheck(initialCell, TwoTipPaths.sideFlowerToHiveCheck(context.follower.pose(), check));
        } else {
            driveToOppositeSideShot();
        }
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
            hiveCheckWaitTimer.reset();
        }
        return hiveCheckTagSeen || hiveCheckWaitTimer.seconds() >= timeoutSeconds;
    }

    private boolean canFinishFlowerGrab(StallProtectedPathAction approach) {
        // Wall contact can end the drive early. Keep collecting from the actual stopped pose.
        Action.Result approachResult = approach.result();
        return canLeaveIntakePath(approachResult == Action.Result.SUCCEEDED
                        || approachResult == Action.Result.TIMED_OUT,
                flowerCollect, FLOWER_WAIT_SECONDS, FLOWER_SHIMMY_SIDE_INCHES);
    }

    private boolean canLeaveIntakePath(boolean pathFinished, Action collect, double waitSeconds, double shimmySideInches) {
        Follower follower = context.follower;
        if (pathTest) return canAdvanceAfter(pathFinished);
        if (shimmyCenter == null) {
            if (!pathFinished) return false;
            shimmyCenter = follower.pose();
            collectionTimer.reset();
            lastShimmyStep = -1;
            collect.start();
        }
        collect.update();
        if (collect.isFinished()) {
            if (lastShimmyStep >= 0) follower.stop();
            shimmyCenter = null;
            return true;
        }

        double shimmyTime = collectionTimer.seconds() - waitSeconds;
        if (shimmyTime >= 0) {
            int step = (int) (shimmyTime / SHIMMY_STEP_SECONDS) % 4;
            if (step != lastShimmyStep) {
                // Back, forward to center, left, right to center in the robot's frame.
                double forward = step == 0 ? -(shimmySideInches + SHIMMY_EXTRA_BACKUP_INCHES) : 0;
                double left = step == 2 ? shimmySideInches : 0;
                double h = shimmyCenter.heading();
                follower.hold(new Pose(shimmyCenter.x() + forward * Math.cos(h) - left * Math.sin(h),
                        shimmyCenter.y() + forward * Math.sin(h) + left * Math.cos(h), h));
                lastShimmyStep = step;
            }
        }
        return false;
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
        shimmyCenter = null;
        timedOutShot = null;
        sideFlowerLineupMissed = false;
        gardenShotOnOppositeSide = false;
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
        machine.stop();
        preloadShot.stop();
        shoot.stop();
        if (sideFlowerShot != null) sideFlowerShot.stop();
        gardenCollect.stop();
        flowerCollect.stop();
        if (flowerApproach != null) flowerApproach.stop();
        if (gardenApproach != null) gardenApproach.stop();
        if (sideFlowerApproach != null) sideFlowerApproach.stop();
        if (!isFinished()) {
            flowerRamp.raise();
            result = Result.CANCELLED;
        }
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
        if (shimmyCenter != null) {
            String location = current == State.TO_GARDEN ? "Garden"
                    : current == State.APPROACH_SIDE_FLOWER ? "Side Flower" : "Rear Flower";
            return (lastShimmyStep < 0 ? "Collecting at " : "Shimmy at ") + location;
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
            return "Driving to opposite-side Garden shooting pose";
        }
        if ((current == State.CHECK_START_SIDE_HIVE || current == State.CHECK_GARDEN_HIVE) && hiveCheckPathFinished) {
            int timeoutSeconds = current == State.CHECK_GARDEN_HIVE
                    ? GARDEN_HIVE_WAIT_SECONDS : AutoConfig.DEFAULT_HIVE_WAIT_SECONDS;
            return String.format("%s (%.1f / %ds)", current.label,
                    hiveCheckWaitTimer.seconds(), timeoutSeconds);
        }
        if (context.config.hiveDetectionEnabled
                && (current == State.RETURN_FROM_SIDE_FLOWER || current == State.SHOOT_SIDE_FLOWER)) {
            return current.label + (hiveCheckTagSeen ? " | Starting-side Hive tag seen" : " | No starting-side Hive tag");
        }
        return "Running " + current.label;
    }
}
