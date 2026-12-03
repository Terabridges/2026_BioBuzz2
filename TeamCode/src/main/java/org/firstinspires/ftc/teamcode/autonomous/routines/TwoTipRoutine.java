package org.firstinspires.ftc.teamcode.autonomous.routines;

import android.annotation.SuppressLint;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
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

/** Unified Two Tip route handling both Close (Audience) and Far (Rear) start sides. */
public final class TwoTipRoutine implements AutoRoutine {
    private static final double GARDEN_WAIT_SECONDS = 0.75;
    private static final double GARDEN_SHIMMY_SECONDS = 1.5;
    private static final double FLOWER_WAIT_SECONDS = 1.0;
    private static final double FLOWER_SHIMMY_SECONDS = 1.25;
    private static final double SHIMMY_STEP_SECONDS = 0.25;
    private static final double GARDEN_SHIMMY_INCHES = 2.0;
    private static final double FLOWER_SHIMMY_INCHES = 1.0;
    private static final double SIDE_FLOWER_POSITION_TOLERANCE = 4.0;

    private enum State {
        WAIT_FOR_HIVE("Waiting for hive tip"),
        SHOOT_PRELOAD("Shoot preload"),

        // Close Route Specific States
        TO_GARDEN("1/5 Start to Garden"),
        CROSS_FIELD("2/5 Garden to rear Flower lineup"),
        SHOOT_GARDEN("Shoot Garden collection"),
        TURN_TO_FLOWER("3/5 Turn toward rear Flower"),

        // Shared / Far States
        TO_FLOWER_INTAKE("Approach rear Flower"),
        SHOOT_FLOWER("Shoot rear Flower collection"),
        TO_SIDE_FLOWER("Drive to side Flower lineup"),
        APPROACH_SIDE_FLOWER("Approach side Flower and collect"),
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
    private final StallProtectedPathAction sideFlowerApproach;

    private final Action shoot;
    private final Action flowerShot;
    private final Action flowerCollect;
    private final Action gardenCollect;
    private final ElapsedTime collectionTimer = new ElapsedTime();
    private final ElapsedTime waitTimer = new ElapsedTime();
    private Pose shimmyCenter;
    private int lastShimmyStep;
    private final StateMachine machine;
    private boolean previousAdvance;
    private boolean advancePressed;
    private boolean waitingForAdvance;
    private State timedOutShot;
    private boolean sideFlowerApproachFailed;
    private Result result = Result.READY;

    private boolean isHiveTipped = false;

    public TwoTipRoutine(AutoContext context) {
        this(context, false);
    }

    public TwoTipRoutine(AutoContext context, boolean collectSideFlower) {
        this.context = context;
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
        sideFlowerApproach = collectSideFlower ? new StallProtectedPathAction(context.follower,
                TwoTipPaths.sideFlowerApproach(context.config.alliance)) : null;

        shoot = context.mechanismAction(robot -> new ShootAction(robot.outtake, robot.intake, () -> true, 5.0));
        flowerShot = collectSideFlower ? context.mechanismAction(robot ->
                new ShootAction(robot.outtake, robot.intake, () -> true, 5.0, true)) : shoot;
        flowerCollect = context.mechanismAction(robot ->
                new CollectAction(robot.intake, 4, FLOWER_WAIT_SECONDS + FLOWER_SHIMMY_SECONDS, 0.15));
        gardenCollect = context.mechanismAction(robot ->
                new CollectAction(robot.intake, 4, GARDEN_WAIT_SECONDS + GARDEN_SHIMMY_SECONDS, 0.15));
        machine = buildMachine(paths);
    }

    private StateMachine buildMachine(TwoTipPaths paths) {
        Follower follower = context.follower;
        Pose turnTarget = FieldPoses.forAlliance(FieldPoses.TwoTip.REAR_FLOWER_FACING_WALL, context.config.alliance);
        Pose sideFlower = FieldPoses.forAlliance(FieldPoses.ThreeTip.SIDE_FLOWER, context.config.alliance);
        return new StateMachineBuilder()
                .state(State.WAIT_FOR_HIVE)
                .transition(() -> !waitForHive || isHiveTipped
                                || waitTimer.seconds() >= context.config.maxHiveWaitSeconds || (pathTest && advancePressed),
                        State.SHOOT_PRELOAD, () -> {
                            context.runMechanism(robot -> robot.outtake.enableShooting(context.config.alliance, initialCell));
                            shoot.start();
                        })

                .state(State.SHOOT_PRELOAD)
                .loop(shoot::update)
                .transition(this::shotTimedOut, State.TO_PARK, () -> timedOutShot = State.SHOOT_PRELOAD)
                // BRANCH: Close goes to Garden. Far skips directly to the Flower.
                .transition(() -> shotComplete() && (!pathTest || advancePressed),
                        isClose ? State.TO_GARDEN : State.TO_FLOWER_INTAKE,
                        () -> {
                            context.runMechanism(robot -> robot.intake.collect());
                            if (isClose) gardenApproach.start();
                            else flowerApproach.start();
                })

                // ==========================================
                // Close Route Specific States
                // ==========================================
                .state(State.TO_GARDEN)
                .loop(() -> { if (isClose) gardenApproach.update(); })
                .transition(() -> isClose && canLeaveIntakePath(gardenApproach.result() == Action.Result.SUCCEEDED
                        || gardenApproach.result() == Action.Result.TIMED_OUT, gardenCollect,
                        GARDEN_WAIT_SECONDS, GARDEN_SHIMMY_INCHES), State.CROSS_FIELD, () -> {
                    context.runMechanism(robot -> robot.outtake.setTargetCell(initialCell.opposite()));
                    follower.follow(paths.gardenToRearFlowerLineup);
                })
                .state(State.CROSS_FIELD)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_GARDEN, shoot::start)
                .state(State.SHOOT_GARDEN)
                .loop(shoot::update)
                .transition(this::shotTimedOut, State.TO_PARK, () -> timedOutShot = State.SHOOT_GARDEN)
                .transition(this::shotComplete, State.TURN_TO_FLOWER, () -> follower.hold(turnTarget))
                .state(State.TURN_TO_FLOWER)
                .transition(() -> canAdvanceAfter(atTurnTarget(follower.pose(), turnTarget)), State.TO_FLOWER_INTAKE, () -> {
                    context.runMechanism(robot -> {
                        robot.intake.ramp.setRampDown();
                        robot.intake.collect();
                    });
                    flowerApproach.start();
                })

                // ==========================================
                // Shared States (Far joins back in here)
                // ==========================================
                .state(State.TO_FLOWER_INTAKE)
                .loop(flowerApproach::update)
                // A stall stops the drivetrain, then collection continues just as it does at the endpoint.
                .transition(() -> canLeaveIntakePath(flowerApproach.result() == Action.Result.SUCCEEDED
                                || flowerApproach.result() == Action.Result.TIMED_OUT,
                        flowerCollect, FLOWER_WAIT_SECONDS, FLOWER_SHIMMY_INCHES),
                        State.SHOOT_FLOWER, flowerShot::start)
                .state(State.SHOOT_FLOWER)
                .loop(flowerShot::update)
                .transition(() -> flowerShot.result() == Action.Result.TIMED_OUT,
                        sideFlowerApproach == null ? State.TO_PARK : State.TO_SIDE_FLOWER,
                        () -> timedOutShot = State.SHOOT_FLOWER)
                .transition(() -> flowerShot.result() == Action.Result.SUCCEEDED
                                && (sideFlowerApproach == null || !pathTest || advancePressed),
                        sideFlowerApproach == null ? State.TO_PARK : State.TO_SIDE_FLOWER)

                .state(State.TO_SIDE_FLOWER)
                .onEnter(() -> follower.follow(TwoTipPaths.rearFlowerToSideFlowerLineup(
                        follower.pose(), context.config.alliance)))
                .transition(this::canAdvanceAfterDrive, State.APPROACH_SIDE_FLOWER)
                .state(State.APPROACH_SIDE_FLOWER)
                .onEnter(() -> {
                    context.runMechanism(robot -> robot.intake.collect());
                    sideFlowerApproach.start();
                })
                .loop(() -> sideFlowerApproach.update())
                .transition(() -> sideFlowerApproach.isFinished() && shimmyCenter == null
                                && follower.pose().distance(sideFlower) > SIDE_FLOWER_POSITION_TOLERANCE,
                        State.TO_PARK, () -> {
                            sideFlowerApproachFailed = true;
                            context.runMechanism(robot -> robot.intake.stopCollecting());
                        })
                .transition(() -> canLeaveIntakePath(sideFlowerApproach.isFinished(), flowerCollect,
                        FLOWER_WAIT_SECONDS, FLOWER_SHIMMY_INCHES), State.RETURN_FROM_SIDE_FLOWER,
                        () -> follower.follow(TwoTipPaths.sideFlowerToFarShot(
                                follower.pose(), context.config.alliance)))
                .state(State.RETURN_FROM_SIDE_FLOWER)
                .transition(this::canAdvanceAfterDrive, State.SHOOT_SIDE_FLOWER, flowerShot::start)
                .state(State.SHOOT_SIDE_FLOWER)
                .loop(flowerShot::update)
                .transition(() -> flowerShot.result() == Action.Result.TIMED_OUT,
                        State.TO_PARK, () -> timedOutShot = State.SHOOT_SIDE_FLOWER)
                .transition(() -> flowerShot.result() == Action.Result.SUCCEEDED && (!pathTest || advancePressed),
                        State.TO_PARK)

                .state(State.TO_PARK)
                .onEnter(() -> ParkPaths.followFromCurrentPose(follower, context.config.alliance))
                .transition(() -> !follower.isBusy(), State.DONE, () -> context.runMechanism(robot -> {
                    robot.intake.ramp.setRampUp();
                    // The OpMode stops this loop, so apply the servo command now.
                    robot.intake.ramp.update();
                }))
                .state(State.DONE)
                .build();
    }

    private boolean shotComplete() { return shoot.result() == Action.Result.SUCCEEDED; }
    private boolean shotTimedOut() { return shoot.result() == Action.Result.TIMED_OUT; }

    private boolean canLeaveIntakePath(boolean pathFinished, Action collect, double waitSeconds, double shimmyInches) {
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
                double forward = step == 0 ? -shimmyInches : 0;
                double left = step == 2 ? shimmyInches : 0;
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
        shimmyCenter = null;
        timedOutShot = null;
        sideFlowerApproachFailed = false;
        result = Result.RUNNING;

        waitTimer.reset();
        machine.setState(State.WAIT_FOR_HIVE);
        machine.start();
        machine.update();
    }

    @Override public void update() {
        if (result != Result.RUNNING) return;

        boolean pressed = context.pathTestAdvanceDown();
        advancePressed = pressed && !previousAdvance;
        previousAdvance = pressed;

        if (waitForHive && machine.getState() == State.WAIT_FOR_HIVE) {
            context.runMechanism(robot -> isHiveTipped = robot.vision.hasHuskyLensTag());
        }

        machine.update();
        if (machine.getState() == State.DONE) {
            machine.stop();
            result = timedOutShot != null || sideFlowerApproachFailed ? Result.TIMED_OUT : Result.SUCCEEDED;
        }
    }

    @Override public void stop() {
        machine.stop();
        shoot.stop();
        if (flowerShot != shoot) flowerShot.stop();
        gardenCollect.stop();
        flowerCollect.stop();
        if (flowerApproach != null) flowerApproach.stop();
        if (gardenApproach != null) gardenApproach.stop();
        if (sideFlowerApproach != null) sideFlowerApproach.stop();
        if (!isFinished()) result = Result.CANCELLED;
    }

    @Override public Result result() { return result; }

    @SuppressLint("DefaultLocale")
    @Override public String state() {
        if (sideFlowerApproachFailed) return isFinished()
                ? "Parked | Side Flower was out of reach" : "Parking | Side Flower was out of reach";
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
        if (pathTest && current == State.SHOOT_FLOWER && sideFlowerApproach != null) {
            return "Press A for Side Flower";
        }
        if (pathTest && current == State.SHOOT_SIDE_FLOWER) return "Press A to Park";

        if (waitingForAdvance) return "Press A to advance | Finished " + current.label;
        return "Running " + current.label;
    }
}
