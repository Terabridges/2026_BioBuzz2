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
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.paths.ParkPaths;
import org.firstinspires.ftc.teamcode.autonomous.paths.StallProtectedPathAction;
import org.firstinspires.ftc.teamcode.autonomous.paths.ThreeTipPaths;
import org.firstinspires.ftc.teamcode.autonomous.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.firstinspires.ftc.teamcode.utility.visionUtility.HuskyLensHiveTags;

/** Unified Three Tip route handling both Close (Audience, 4 paths) and Far (Rear, 5 paths) start sides. */
public final class ThreeTipRoutine implements AutoRoutine {
    private static final double COLLECTION_TIMEOUT_SECONDS = 2.25;
    private static final double FLOWER_PICKUP_BACKUP_INCHES = 1.5; // PickupMovement's Flower reset move


    private enum State {
        WAIT_FOR_HIVE_PRELOAD("Waiting for hive tip (Preload)"),
        SHOOT_PRELOAD("Shoot preload"),

        // Far-only first leg (Start -> Rear Flower)
        TO_FAR_REAR_FLOWER("Far 1/5 Start to Rear Flower"),
        SHOOT_REAR_FLOWER("Shoot Rear Flower"),

        // Shared Garden leg (Start -> Garden on Close; Rear Flower -> Garden on Far)
        TO_GARDEN("Drive to Garden"),
        WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN("Waiting for alliance & hive tip (Garden)"),
        SHOOT_GARDEN("Shoot Garden"),

        // Shared Side Flower leg (Garden -> Side Flower -> Shoot -> Park)
        TURN_TO_SIDE_FLOWER("Turn toward Side Flower"),
        TO_SIDE_FLOWER_LINEUP("Drive to Side Flower lineup"),
        LOWER_SIDE_RAMP("Lower ramp for Side Flower"),
        TO_SIDE_FLOWER("Drive to Side Flower"),
        CHECK_SIDE_FLOWER_LOAD("Check Side Flower load"),
        BACK_UP_FROM_SIDE_FLOWER("Back up from Side Flower"),
        COLLECT_AFTER_SIDE_FLOWER_BACKUP("Keep intaking after Side Flower backup"),
        CHECK_HIVE_AFTER_SIDE_FLOWER("Wait for audience-side Hive tags after Side Flower"),
        DRIVE_SIDE_FLOWER_TO_SHOOT("Drive Side Flower to Shoot"),
        SHOOT_SIDE_FLOWER("Shoot Side Flower"),
        DRIVE_GARDEN_TO_SHOOT("Drive Garden collection to Shoot"),
        SHOOT_GARDEN_FINAL("Shoot Garden before Park"),

        TO_PARK("Drive to Park"),
        DONE("");

        final String label;
        State(String label) { this.label = label; }
    }

    private final AutoContext context;
    private final FlowerRamp flowerRamp;
    private final boolean pathTest;
    private final boolean waitForHive;
    private final boolean isClose;
    private final boolean sideFlowerFirst;

    private final TurretAim.Cell preloadCell;

    private final StallProtectedPathAction farRearFlowerApproach;
    private StallProtectedPathAction gardenApproach;
    private StallProtectedPathAction sideFlowerApproach; // Side Flower first: built at the line-up
    private final Path sideFlowerToShootPath;

    private final Action preloadShot;
    private final Action shoot;
    private final Action sideFlowerShot;
    private final Action startSideGardenShot;
    private final Action gardenCollect;
    private final Action flowerCollect;

    private final ElapsedTime waitTimer = new ElapsedTime();
    private final ElapsedTime allianceTimer = new ElapsedTime();
    private final ElapsedTime rampTimer = new ElapsedTime();
    private final ElapsedTime collectionTimer = new ElapsedTime(); // Side Flower recovery intake

    private final PickupMovement pickupMovement;
    private final StateMachine machine;
    private boolean previousAdvance;
    private boolean advancePressed;
    private boolean waitingForAdvance;
    private boolean shotFailed;
    private Pose redAudienceHiveCheckPose;
    private boolean startingCellTagSeen;
    private boolean hiveCheckDriveFinished;
    private Result result = Result.READY;

    private boolean isHiveTipped = false;

    public ThreeTipRoutine(AutoContext context) {
        this.context = context;
        flowerRamp = new FlowerRamp(context);
        // Flower pickup backup 1.5 in. instead of Two Tip Plus's 1 in. (team's pick, 2026-12-12), driven as a
        // short path out and back: the pose hold moved only 0.1-0.5 in. of 1 in. (12-12 rlogs)
        pickupMovement = new PickupMovement(context, FLOWER_PICKUP_BACKUP_INCHES, true);
        this.waitForHive = context.config.hasHiveWait();
        this.pathTest = context.mode == AutoContext.Mode.PATH_TEST;
        this.isClose = context.config.redRouteSide() == StartSide.AUDIENCE;
        // Red audience and its Blue mirror (Blue rear) with detection on: Side Flower first, then the Hive check
        this.sideFlowerFirst = isClose && context.config.hiveDetectionEnabled;

        preloadCell = context.config.startSide == StartSide.AUDIENCE ? TurretAim.Cell.CLOSE : TurretAim.Cell.FAR;

        ThreeTipPaths paths = new ThreeTipPaths(context.config.startPose, context.config.alliance);

        if (isClose) {
            farRearFlowerApproach = null;
            gardenApproach = sideFlowerFirst ? null
                    : new StallProtectedPathAction(context.follower, paths.closeStartToGarden);
            sideFlowerApproach = sideFlowerFirst ? null
                    : new StallProtectedPathAction(context.follower, paths.closeGardenToSideFlower);
            sideFlowerToShootPath = paths.closeSideFlowerToShoot;
        } else {
            farRearFlowerApproach = new StallProtectedPathAction(context.follower, paths.farStartToRearFlower);
            gardenApproach = new StallProtectedPathAction(context.follower, paths.farRearFlowerToGarden);
            sideFlowerApproach = new StallProtectedPathAction(context.follower, paths.farGardenToSideFlower);
            sideFlowerToShootPath = paths.farSideFlowerToShoot;
        }

        preloadShot = context.mechanismAction(robot -> ShootAction.preload(robot.outtake, robot.intake, () -> true, 5.0));
        shoot = context.mechanismAction(robot -> ShootAction.afterPath(robot.outtake, robot.intake, 5.0, false));
        // Same as Two Tip Plus's side Flower shot (skips an empty batch). Shots from the start-side spot (near
        // where the preload was shot) add the preload's aim offset too (2026-12-10).
        sideFlowerShot = context.mechanismAction(robot -> ShootAction.afterPath(robot.outtake, robot.intake,
                5.0, true, () -> true, this::shootsFromStartSideSpot));
        startSideGardenShot = context.mechanismAction(robot -> ShootAction.afterPath(robot.outtake, robot.intake,
                5.0, false, () -> true, () -> true));
        gardenCollect = context.mechanismAction(robot ->
                CollectAction.forGarden(robot.intake, COLLECTION_TIMEOUT_SECONDS,
                        CollectAction.FULL_CONFIRM_SECONDS));
        flowerCollect = context.mechanismAction(robot ->
                CollectAction.forFlower(robot.intake, COLLECTION_TIMEOUT_SECONDS,
                        CollectAction.FULL_CONFIRM_SECONDS));

        machine = buildMachine();
    }

    private StateMachine buildMachine() {
        Follower follower = context.follower;
        Pose turnTarget = FieldPoses.forAlliance(FieldPoses.ThreeTip.AUDIENCE_FLOWER_FACING_WALL, context.config.alliance);

        return new StateMachineBuilder()
                // --- PRELOAD ---
                .state(State.WAIT_FOR_HIVE_PRELOAD)
                // If close, bypass the hive condition check entirely
                .transition(() -> isClose || hiveConditionMet(), State.SHOOT_PRELOAD, () -> {
                    context.runMechanism(robot -> robot.outtake.enableShooting(context.config.alliance, preloadCell));
                    preloadShot.start();
                })
                .state(State.SHOOT_PRELOAD)
                .loop(preloadShot::update)
                .transition(() -> canAdvanceAfterShot(preloadShot),
                        sideFlowerFirst ? State.TO_SIDE_FLOWER_LINEUP
                                : isClose ? State.TO_GARDEN : State.TO_FAR_REAR_FLOWER,
                        () -> {
                            recordShotTimeout(preloadShot);
                            // Later start-side shots: Outtake.threeTipShotRpmOffset (opposite-side shots: none)
                            context.runMechanism(robot -> robot.outtake.setThreeTipShots(Outtake.ThreeTipShots.LATER));
                            if (sideFlowerFirst) {
                                // Like Two Tip Plus: line up with the ramp up, lower it, then creep in
                                follower.follow(ThreeTipPaths.redAudienceStartToSideFlowerLineup(
                                        context.config.startPose, context.config.alliance));
                            } else if (isClose) {
                                context.runMechanism(robot -> robot.intake.collect());
                                gardenApproach.start();
                            } else {
                                startFlowerGrab(farRearFlowerApproach);
                            }
                        })

                // --- FAR-ONLY LEG: REAR FLOWER ---
                .state(State.TO_FAR_REAR_FLOWER)
                .loop(() -> { if (!isClose) farRearFlowerApproach.update(); })
                .transition(() -> !isClose && canLeaveIntakePath(
                                farRearFlowerApproach.result() == Action.Result.SUCCEEDED
                                        || farRearFlowerApproach.result() == Action.Result.TIMED_OUT,
                                flowerCollect, PickupMovement.Location.FLOWER),
                        State.SHOOT_REAR_FLOWER, shoot::start)
                .state(State.SHOOT_REAR_FLOWER)
                .loop(shoot::update)
                .transition(() -> canAdvanceAfterShot(shoot), State.TO_GARDEN, () -> {
                    recordShotTimeout(shoot);
                    flowerRamp.scheduleRaise();
                    context.runMechanism(robot -> {
                        robot.intake.collect();
                        robot.outtake.setTargetCell(preloadCell.opposite());
                    });
                    gardenApproach.start();
                })

                // --- SHARED LEG 1: GARDEN (COMBINED WAIT) ---
                .state(State.TO_GARDEN)
                .loop(() -> gardenApproach.update())
                .transition(() -> canLeaveIntakePath(
                                gardenApproach.result() == Action.Result.SUCCEEDED
                                        || gardenApproach.result() == Action.Result.TIMED_OUT,
                                gardenCollect, PickupMovement.Location.GARDEN),
                        sideFlowerFirst ? State.DRIVE_GARDEN_TO_SHOOT : State.WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN, () -> {
                            if (sideFlowerFirst) {
                                // Audience Cell was up at the check: shoot the Garden balls there too
                                follower.follow(TwoTipPaths.hiveCheckToStartSideShot(
                                        follower.pose(), context.config.startPose, context.config.alliance));
                            } else {
                                allianceTimer.reset();
                                waitTimer.reset();
                            }
                        })
                .state(State.WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN)
                // If Far (!isClose) bypass instantly. Otherwise require Alliance + Hive timers.
                .transition(() -> !isClose || ((allianceTimer.seconds() >= context.config.partnerWaitSeconds || (pathTest && advancePressed))
                                && hiveConditionMet()),
                        State.SHOOT_GARDEN, shoot::start)
                .state(State.SHOOT_GARDEN)
                .loop(shoot::update)
                .transition(() -> canAdvanceAfterShot(shoot), State.TURN_TO_SIDE_FLOWER, () -> {
                    recordShotTimeout(shoot);
                    follower.hold(new Pose(follower.pose().x(), follower.pose().y(), turnTarget.heading()));
                })

                // --- SHARED LEG 2: SIDE FLOWER -> SHOOT -> PARK ---
                .state(State.TURN_TO_SIDE_FLOWER)
                .transition(() -> canAdvanceAfter(atTurnTarget(follower.pose(), turnTarget)),
                        State.TO_SIDE_FLOWER, () -> startFlowerGrab(sideFlowerApproach))
                .state(State.TO_SIDE_FLOWER_LINEUP)
                .transition(this::canAdvanceAfterDrive, State.LOWER_SIDE_RAMP, () -> {
                    flowerRamp.lower();
                    context.runMechanism(robot -> robot.intake.collect());
                    rampTimer.reset();
                })
                .state(State.LOWER_SIDE_RAMP)
                .transition(() -> pathTest || rampTimer.seconds() >= TwoTipRoutine.RAMP_LOWER_SECONDS,
                        State.TO_SIDE_FLOWER, () -> {
                            sideFlowerApproach = new StallProtectedPathAction(follower,
                                    TwoTipPaths.sideFlowerApproach(follower.pose(), context.config.alliance,
                                            ThreeTipPaths.sideFlowerExtraTowardWallInches));
                            sideFlowerApproach.start();
                        })
                .state(State.TO_SIDE_FLOWER)
                .loop(() -> sideFlowerApproach.update())
                .transition(() -> canLeaveIntakePath(
                                sideFlowerApproach.result() == Action.Result.SUCCEEDED
                                        || sideFlowerApproach.result() == Action.Result.TIMED_OUT,
                                flowerCollect, PickupMovement.Location.FLOWER),
                        State.CHECK_SIDE_FLOWER_LOAD, () -> {
                            if (sideFlowerFirst) {
                                // From where the intake stopped (before any recovery backup), like Two Tip Plus
                                redAudienceHiveCheckPose = TwoTipPaths.sideFlowerHiveCheckPose(
                                        follower.pose(), context.config.alliance);
                            }
                            if (flowerCollect.result() == Action.Result.TIMED_OUT) {
                                context.runMechanism(robot -> robot.intake.collect());
                            }
                        })
                // Same recovery as Two Tip Plus (2026-12-12): collect timed out and not full -> back up 2 in.
                // with the ramp still down, keep intaking 0.6 s, then leave. departSideFlower raises the ramp.
                .state(State.CHECK_SIDE_FLOWER_LOAD)
                .transition(this::needsFlowerRecovery, State.BACK_UP_FROM_SIDE_FLOWER,
                        () -> follower.follow(TwoTipPaths.backUpForFlowerShot(follower.pose())))
                .transition(() -> sideFlowerFirst, State.CHECK_HIVE_AFTER_SIDE_FLOWER, this::departSideFlower)
                .transition(() -> true, State.DRIVE_SIDE_FLOWER_TO_SHOOT, this::departSideFlower)
                .state(State.BACK_UP_FROM_SIDE_FLOWER)
                .transition(this::canAdvanceAfterDrive, State.COLLECT_AFTER_SIDE_FLOWER_BACKUP,
                        collectionTimer::reset)
                .state(State.COLLECT_AFTER_SIDE_FLOWER_BACKUP)
                .transition(() -> flowerRecoveryIntakeDone() && sideFlowerFirst,
                        State.CHECK_HIVE_AFTER_SIDE_FLOWER, this::departSideFlower)
                .transition(this::flowerRecoveryIntakeDone, State.DRIVE_SIDE_FLOWER_TO_SHOOT,
                        this::departSideFlower)
                .state(State.CHECK_HIVE_AFTER_SIDE_FLOWER)
                .transition(this::canLeaveRedAudienceHiveCheck,
                        State.DRIVE_SIDE_FLOWER_TO_SHOOT, () -> {
                            if (startingCellTagSeen) {
                                // Two Tip Plus's start-side shot spot
                                follower.follow(TwoTipPaths.hiveCheckToStartSideShot(
                                        follower.pose(), context.config.startPose, context.config.alliance));
                            } else {
                                driveToOppositeCellShot();
                            }
                        })
                .state(State.DRIVE_SIDE_FLOWER_TO_SHOOT)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_SIDE_FLOWER, () -> {
                    context.runMechanism(robot -> robot.intake.stopCollecting());
                    sideFlowerShot.start();
                })
                .state(State.SHOOT_SIDE_FLOWER)
                .loop(sideFlowerShot::update)
                // Red audience: audience tags seen -> on to the Garden; timed out -> park (no time for the Garden)
                .transition(() -> goesToGardenAfterSideFlower() && canAdvanceAfterShot(sideFlowerShot),
                        State.TO_GARDEN, () -> {
                    recordShotTimeout(sideFlowerShot);
                    context.runMechanism(robot -> robot.intake.collect());
                    gardenApproach = new StallProtectedPathAction(follower,
                            ThreeTipPaths.redAudienceShotToGarden(follower.pose(), context.config.alliance));
                    gardenApproach.start();
                })
                .transition(() -> !goesToGardenAfterSideFlower() && canAdvanceAfterShot(sideFlowerShot),
                        State.TO_PARK, () -> recordShotTimeout(sideFlowerShot))
                .state(State.DRIVE_GARDEN_TO_SHOOT)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_GARDEN_FINAL, startSideGardenShot::start)
                .state(State.SHOOT_GARDEN_FINAL)
                .loop(startSideGardenShot::update)
                .transition(() -> canAdvanceAfterShot(startSideGardenShot), State.TO_PARK,
                        () -> recordShotTimeout(startSideGardenShot))

                // --- PARK & END ---
                .state(State.TO_PARK)
                .onEnter(() -> ParkPaths.followFromCurrentPose(follower, context.config.alliance,
                        context.config.parkSpot))
                .transition(() -> !flowerRamp.isRaisePending() && canAdvanceAfterDrive(), State.DONE)
                .state(State.DONE)
                .build();
    }

    private void startFlowerGrab(StallProtectedPathAction approach) {
        flowerRamp.lower();
        context.runMechanism(robot -> robot.intake.collect());
        approach.start();
    }

    private boolean needsFlowerRecovery() {
        return flowerCollect.result() == Action.Result.TIMED_OUT
                && context.testMechanism(robot -> !robot.intake.spinner.isFull());
    }

    private boolean flowerRecoveryIntakeDone() {
        return collectionTimer.seconds() >= TwoTipRoutine.FLOWER_RECOVERY_INTAKE_SECONDS;
    }

    /** Leaves the Side Flower: to the Hive check (Side Flower first) or straight to the shot. */
    private void departSideFlower() {
        Pose start = context.follower.pose();
        if (sideFlowerFirst) {
            startRedAudienceHiveCheck(TwoTipPaths.sideFlowerToHiveCheck(start, redAudienceHiveCheckPose));
        } else {
            context.follower.follow(sideFlowerToShootPath);
        }
        // Ramp up 40% of the way along the departure (the 0.5 s raise hit the side Flower)
        flowerRamp.scheduleRaiseAtCompletion(FlowerRamp.SIDE_FLOWER_RAISE_COMPLETION);
    }

    private void startRedAudienceHiveCheck(Path path) {
        startingCellTagSeen = false;
        hiveCheckDriveFinished = false;
        context.runMechanism(robot -> robot.outtake.setTargetCell(preloadCell));
        context.follower.follow(path);
    }

    @Override public HiveCheck hiveCheck() {
        if (result != Result.RUNNING) return null;
        switch ((State) machine.getState()) {
            case WAIT_FOR_HIVE_PRELOAD:
                return waitForHive && !isClose ? HiveCheck.WAIT_FOR_HIVE_PRELOAD : null;
            case WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN:
                return waitForHive && isClose ? HiveCheck.WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN : null;
            case CHECK_HIVE_AFTER_SIDE_FLOWER: return HiveCheck.CHECK_HIVE_AFTER_SIDE_FLOWER;
            default: return null;
        }
    }

    /**
     * Red audience (Side Flower first) check, 2026-12-10: wait at the Side Flower check spot for the audience
     * (start-side) Cell's tags, up to hiveCheckTimeoutSeconds() after arriving. Seen = that Cell is up (the
     * preload didn't tip it, or the alliance tipped it back): shoot there, then Garden, shoot there, park.
     * Timed out = shoot the opposite Cell and park.
     */
    private boolean canLeaveRedAudienceHiveCheck() {
        // Path Test drives the longer, tags-seen route (start side, Garden), stepping with A
        if (pathTest) {
            startingCellTagSeen = true;
            return canAdvanceAfterDrive();
        }
        if (!startingCellTagSeen) {
            startingCellTagSeen = context.testMechanism(robot -> HuskyLensHiveTags.seesCell(
                    robot.vision, context.config.alliance, context.config.startSide));
        }
        if (context.follower.isBusy()) return false;
        if (!hiveCheckDriveFinished) {
            hiveCheckDriveFinished = true;
            waitTimer.reset();
        }
        return startingCellTagSeen || waitTimer.seconds() >= hiveCheckTimeoutSeconds();
    }

    private int hiveCheckTimeoutSeconds() {
        return context.config.hasHiveWait() ? context.config.maxHiveWaitSeconds
                : AutoConfig.THREE_TIP_HIVE_CHECK_SECONDS;
    }

    /** Hive-check route with the audience-side tags seen: the Side Flower shot is from the start-side spot. */
    private boolean shootsFromStartSideSpot() {
        return sideFlowerFirst && startingCellTagSeen;
    }

    private boolean goesToGardenAfterSideFlower() {
        return sideFlowerFirst && startingCellTagSeen;
    }

    private void driveToOppositeCellShot() {
        context.runMechanism(robot -> robot.outtake.setTargetCell(preloadCell.opposite()));
        context.follower.follow(TwoTipPaths.toRearFlowerLineup(context.follower.pose(), context.config.alliance));
    }

    private boolean hiveConditionMet() {
        return !waitForHive || isHiveTipped || waitTimer.seconds() >= context.config.maxHiveWaitSeconds
                || (pathTest && advancePressed);
    }

    private boolean canAdvanceAfterShot(Action shot) {
        return shot.result() == Action.Result.TIMED_OUT || canAdvanceAfter(shot.result() == Action.Result.SUCCEEDED);
    }

    private void recordShotTimeout(Action shot) {
        if (shot.result() == Action.Result.TIMED_OUT) shotFailed = true;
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
        return Math.abs(error) <= Math.toRadians(5);
    }

    @Override public void start() {
        previousAdvance = context.pathTestAdvanceDown();
        advancePressed = false;
        waitingForAdvance = false;
        shotFailed = false;
        result = Result.RUNNING;

        flowerRamp.raise();
        // Three Tip's own preload aim and RPM offsets (Outtake.threeTipPreload*, 2026-12-12); switched to the
        // later-shot offset once the preload is done. Outtake.init resets it, so TeleOp never gets it.
        context.runMechanism(robot -> robot.outtake.setThreeTipShots(Outtake.ThreeTipShots.PRELOAD));
        waitTimer.reset();
        machine.setState(State.WAIT_FOR_HIVE_PRELOAD);
        machine.start();
        machine.update();
    }

    @Override public void update() {
        if (result != Result.RUNNING) return;
        flowerRamp.update();

        boolean pressed = context.pathTestAdvanceDown();
        advancePressed = pressed && !previousAdvance;
        previousAdvance = pressed;

        State current = (State) machine.getState();

        // Check HuskyLens for all states where we might be waiting for the hive
        if (waitForHive && (current == State.WAIT_FOR_HIVE_PRELOAD
                || current == State.WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN)) {
            context.runMechanism(robot -> isHiveTipped = robot.vision.hasHuskyLensTag());
        }

        machine.update();
        if (machine.getState() == State.DONE) {
            machine.stop();
            result = shotFailed ? Result.TIMED_OUT : Result.SUCCEEDED;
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
        sideFlowerShot.stop();
        startSideGardenShot.stop();
        gardenCollect.stop();
        flowerCollect.stop();
        if (farRearFlowerApproach != null) farRearFlowerApproach.stop();
        if (gardenApproach != null) gardenApproach.stop();
        if (sideFlowerApproach != null) sideFlowerApproach.stop();
    }

    @Override public Result result() { return result; }
    @Override public boolean isParking() { return machine.getState() == State.TO_PARK; }
    @Override public boolean hasParked() { return machine.getState() == State.DONE; }

    @SuppressLint("DefaultLocale")
    @Override public String state() {
        if (result == Result.TIMED_OUT) return "Parked after shot timeout";
        if (result != Result.RUNNING) return result.name();
        State current = (State) machine.getState();

        if (current == State.WAIT_FOR_HIVE_PRELOAD) {
            if (!waitForHive || isClose) return "Skipping hive wait";
            if (pathTest) return "Press A to skip hive wait";
            return String.format("%s (%.1fs elapsed)", current.label, waitTimer.seconds());
        }

        if (current == State.WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN) {
            if (!isClose) return "Skipping alliance/hive wait";
            if (pathTest) return "Press A to advance | Waiting for alliance/hive";

            double partnerWaitRemaining = context.config.partnerWaitSeconds - allianceTimer.seconds();
            String allianceStatus = partnerWaitRemaining <= 0 ? "Clear" : String.format("Wait %.1fs", partnerWaitRemaining);

            String hiveStatus = (!waitForHive) ? "Skip" : (isHiveTipped ? "Seen"
                    : String.format("Wait %.1fs", context.config.maxHiveWaitSeconds - waitTimer.seconds()));

            return String.format("Garden: Alliance [%s] | Hive [%s]", allianceStatus, hiveStatus);
        }

        String pickupActivity = pickupMovement.activity();
        if (pickupActivity != null) {
            String location = current == State.TO_GARDEN ? "Garden"
                    : current == State.TO_SIDE_FLOWER ? "Side Flower" : "End-wall Flower";
            return pickupActivity + " at " + location;
        }

        if (waitingForAdvance) return "Press A to advance | Finished " + current.label;
        if (hiveCheckDriveFinished && current == State.CHECK_HIVE_AFTER_SIDE_FLOWER) {
            return String.format("%s (%.1f / %ds)", current.label, waitTimer.seconds(), hiveCheckTimeoutSeconds());
        }
        return "Running " + current.label;
    }
}
