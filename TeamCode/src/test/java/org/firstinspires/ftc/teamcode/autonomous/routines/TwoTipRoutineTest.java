package org.firstinspires.ftc.teamcode.autonomous.routines;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.sfdev.assembly.state.StateMachine;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoCatalog;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.paths.StallProtectedPathAction;
import org.firstinspires.ftc.teamcode.autonomous.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.config.RobotGeometry;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.Ramp;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.junit.Test;

public class TwoTipRoutineTest {
    private final AutoCatalog.Entry entry = AutoCatalog.ENTRIES.stream()
            .filter(candidate -> candidate.config.alliance == Alliance.RED)
            .filter(candidate -> candidate.config.name.equals("Two Tip"))
            .findFirst().orElseThrow(AssertionError::new);
    private final TestFollower follower = new TestFollower();
    private final AtomicBoolean aDown = new AtomicBoolean();

    @Test public void registeredMechanismRouteCanBeDrivenWithoutHardwareInPathTest() {
        assertEquals(Alliance.RED, entry.config.alliance);
        assertEquals(StartSide.AUDIENCE, entry.config.startSide);
        assertEquals(FieldPoses.RED_AUDIENCE_START, entry.config.startPose);
        assertTrue(entry.requiresRobot);
        AutoRoutine routine = createRoutine(AutoContext.Mode.PATH_TEST);
        routine.start();
        updateWithButton(routine, true);
        assertEquals(1, follower.paths.size());

        for (int step = 0; step < 12 && !routine.isFinished(); step++) {
            follower.busy = false;
            updateWithButton(routine, false);
            updateWithButton(routine, true);
        }
        assertEquals(5, follower.paths.size());
        assertEquals(1, follower.turnCommands);
        assertEquals(AutoRoutine.Result.SUCCEEDED, routine.result());

        assertEquals(0, TwoTipPaths.gardenHiveCheckPose(Alliance.RED, StartSide.AUDIENCE)
                .distance(follower.paths.get(1).endPose()), 1e-6);
        assertEquals(0, TwoTipPaths.gardenOppositeShotPose(Alliance.RED, StartSide.AUDIENCE)
                .distance(follower.paths.get(2).endPose()), 1e-6);
        assertFlowerPose(follower.paths.get(3).get(0), 116.5, 90);
        assertFlowerPose(follower.paths.get(3).endPose(), 128.6157, 90);
        assertFlowerPose(follower.paths.get(4).get(0), 128.6157, 90);
        Pose park = follower.paths.get(4).endPose();
        assertEquals(12.0, park.x(), 1e-6);
        assertEquals(106.75, park.y(), 1e-6);
        assertEquals(FieldPoses.RED_PARK.heading(), park.heading(), 1e-6);
    }

    @Test public void pathTestWaitsForFreshPressAndDiscardsPressesDuringMovement() {
        aDown.set(true);
        AutoRoutine routine = createRoutine(AutoContext.Mode.PATH_TEST);
        routine.start();
        routine.update();
        assertEquals(0, follower.paths.size());

        updateWithButton(routine, false);
        updateWithButton(routine, true);
        assertEquals(1, follower.paths.size());
        updateWithButton(routine, false);
        updateWithButton(routine, true);
        updateWithButton(routine, false);
        follower.busy = false;
        updateWithButton(routine, true);
        routine.update();
        assertEquals(1, follower.paths.size());
        assertTrue(routine.state().contains("Press A to advance"));
        assertEquals(2, follower.stopCommands);

        updateWithButton(routine, false);
        updateWithButton(routine, true);
        assertEquals(2, follower.paths.size());
    }

    @Test public void twoTipPlusCanFinishTheGrabAfterAnEarlyStopNearTheSideFlower() throws Exception {
        AutoRoutine routine = startPlusAtSideFlowerTransit(true);
        Pose lineup = follower.paths.get(4).endPose();
        Pose flower = FieldPoses.ThreeTip.SIDE_FLOWER;
        assertEquals(flower.y(), lineup.y(), 1e-6);

        follower.busy = false;
        updateWithButton(routine, false);
        updateWithButton(routine, true);
        updateWithButton(routine, false);
        assertEquals(6, follower.paths.size());

        // A Flower mechanism can stop the robot before its nominal path endpoint.
        Pose contact = new Pose(flower.x() + 5, flower.y(), flower.heading());
        follower.pose = contact;
        follower.busy = false;
        updateWithButton(routine, false);
        assertEquals(6, follower.paths.size());
        assertTrue(routine.state().contains("Press A to advance"));

        updateWithButton(routine, true);
        routine.update();
        assertEquals(7, follower.paths.size());
        Path checkPath = follower.paths.get(6);
        assertEquals(0, contact.distance(checkPath.get(0)), 1e-6);
        assertEquals(0, TwoTipPaths.startingSideHiveCheckPose(
                new Pose(33, contact.y() - 3), Alliance.RED, StartSide.AUDIENCE)
                .distance(checkPath.endPose()), 1e-6);

        follower.busy = false;
        updateWithButton(routine, false);
        updateWithButton(routine, true);
        assertEquals(8, follower.paths.size());
        Path returnPath = follower.paths.get(7);
        assertEquals(0, checkPath.endPose().distance(returnPath.get(0)), 1e-6);
        assertEquals(0, FieldPoses.TwoTip.REAR_FLOWER_LINEUP.distance(returnPath.endPose()), 1e-6);
    }

    @Test public void twoTipPlusParksIfItNeverReachesTheSideFlowerLineup() throws Exception {
        AutoRoutine routine = startPlusAtSideFlowerTransit(false);
        follower.pose = FieldPoses.TwoTip.REAR_FLOWER_INTAKE;
        follower.busy = false;
        updateWithButton(routine, false);
        updateWithButton(routine, false);
        assertEquals(6, follower.paths.size());
        assertEquals(FieldPoses.RED_PARK.x(), follower.paths.get(5).endPose().x(), 1e-6);
        assertTrue(routine.state().contains("Side Flower lineup out of reach"));
    }

    @Test public void preloadAndGardenShotTimeoutsContinueTheRoute() throws Exception {
        Robot robot = mockRobot();
        TwoTipRoutine routine = createCompetitionRoutineAt(robot, entry.config, false, "SHOOT_PRELOAD");
        Action timedOutShot = mock(Action.class);
        when(timedOutShot.result()).thenReturn(Action.Result.TIMED_OUT);
        Field preload = TwoTipRoutine.class.getDeclaredField("preloadShot");
        preload.setAccessible(true);
        preload.set(routine, timedOutShot);
        Field shoot = TwoTipRoutine.class.getDeclaredField("shoot");
        shoot.setAccessible(true);
        shoot.set(routine, timedOutShot);

        routine.update();
        assertTrue(routine.state().contains("Start to Garden"));
        verify(robot.intake).collect();

        Field gardenCollect = TwoTipRoutine.class.getDeclaredField("gardenCollect");
        gardenCollect.setAccessible(true);
        Action collection = mock(Action.class);
        when(collection.isFinished()).thenReturn(true);
        gardenCollect.set(routine, collection);
        when(robot.vision.hasHuskyLensTag(5)).thenReturn(true);
        follower.busy = false;
        routine.update();
        follower.busy = false;
        routine.update();
        follower.busy = false;
        routine.update();
        routine.update();
        assertTrue(routine.state().contains("Turn toward rear Flower"));
    }

    @Test public void bothVariantsLowerTheRampBeforeTheRearApproachAndRaiseItAfterTheShot() throws Exception {
        for (boolean plus : new boolean[] {false, true}) {
            Robot robot = mockRobot();
            when(robot.intake.spinner.isFull()).thenReturn(true);
            TwoTipRoutine routine = createCompetitionRoutineAt(robot, entry.config, plus, "TURN_TO_FLOWER");
            follower.pose = FieldPoses.TwoTip.REAR_FLOWER_FACING_WALL;
            follower.paths.clear();
            routine.update();
            routine.update();
            verify(robot.intake.ramp).setRampDown();
            verify(robot.intake.ramp, times(2)).update(); // Raised at Start, lowered for the Flower.
            assertTrue(routine.state().contains("Lower ramp"));
            assertTrue(follower.paths.isEmpty());

            Thread.sleep(250);
            routine.update();
            assertEquals(1, follower.paths.size());
            assertFlowerPose(follower.paths.get(0).endPose(), 128.6157, 90);

            finishFlowerCollection(routine, Action.Result.SUCCEEDED);
            follower.busy = false;
            routine.update();
            routine.update();
            assertTrue(routine.state().contains("Shoot rear Flower"));
            verify(robot.intake.ramp).setRampUp();

            Action shot = mock(Action.class);
            when(shot.result()).thenReturn(Action.Result.SUCCEEDED);
            Field shotField = TwoTipRoutine.class.getDeclaredField("shoot");
            shotField.setAccessible(true);
            shotField.set(routine, shot);
            routine.update();
            verify(robot.intake.ramp).setRampUp();
            Thread.sleep(550);
            routine.update();
            verify(robot.intake.ramp, times(2)).setRampUp();
        }
    }

    @Test public void twoTipPlusBacksUpAndKeepsCollectingAfterASideFlowerTimeout() throws Exception {
        Robot robot = mockRobot();
        TwoTipRoutine routine = createCompetitionRoutineAt(robot, entry.config, true, "TO_SIDE_FLOWER");
        setRunStartSideHiveCheck(routine); // the Garden check saw the tip
        follower.pose = FieldPoses.TwoTip.REAR_FLOWER_INTAKE;
        routine.update();
        assertTrue(follower.busy);
        assertEquals(1, follower.paths.size());
        verify(robot.intake).collect();
        verify(robot.intake.ramp, never()).setRampDown();

        Pose lineup = follower.paths.get(0).endPose();
        Pose stoppedShort = new Pose(lineup.x() + 6, lineup.y(), lineup.heading());
        follower.pose = stoppedShort;
        follower.busy = false;
        routine.update();
        Thread.sleep(250);
        routine.update();
        assertEquals(2, follower.paths.size());
        assertEquals(0, stoppedShort.distance(follower.paths.get(1).get(0)), 1e-6);
        assertEquals(12.8843, follower.paths.get(1).endPose().x(), 1e-6);

        finishFlowerCollection(routine, Action.Result.TIMED_OUT);
        Pose intakeStop = follower.pose;
        follower.busy = false;
        routine.update();
        routine.update();
        assertEquals(3, follower.paths.size());
        assertTrue(follower.busy);
        Pose backup = follower.paths.get(2).endPose();
        assertEquals(intakeStop.x() + 2, backup.x(), 1e-6);
        assertEquals(intakeStop.y(), backup.y(), 1e-6);
        verify(robot.intake, times(3)).collect();
        verify(robot.intake, never()).stopCollecting();
        verify(robot.intake.ramp).setRampUp();

        Thread.sleep(550);
        routine.update();
        assertTrue(follower.busy);
        verify(robot.intake.ramp).setRampUp(); // stays down through the backup and recovery pickup

        follower.busy = false;
        routine.update();
        assertTrue(routine.state().contains("Keep intaking after side Flower backup"));
        assertEquals(3, follower.paths.size());
        Thread.sleep(650);
        routine.update();
        assertEquals(4, follower.paths.size());
        Path checkPath = follower.paths.get(3);
        assertEquals(0, backup.distance(checkPath.get(0)), 1e-6);
        assertEquals(0, TwoTipPaths.startingSideHiveCheckPose(
                new Pose(intakeStop.x() + 18, intakeStop.y() - 3), Alliance.RED, StartSide.AUDIENCE)
                .distance(checkPath.endPose()), 1e-6);

        // Leaving the side Flower raises the ramp at 40% of the departure path
        follower.completion = 0.39;
        routine.update();
        verify(robot.intake.ramp).setRampUp();
        follower.completion = 0.4;
        routine.update();
        verify(robot.intake.ramp, times(2)).setRampUp();

        ElapsedTime hiveTimer = mock(ElapsedTime.class);
        replaceHiveWaitTimer(routine, hiveTimer);
        follower.busy = false;
        routine.update();
        verify(hiveTimer, times(2)).reset(); // path end, then settled
        verify(robot.intake, never()).stopCollecting();
        assertEquals(4, follower.paths.size());
        when(hiveTimer.seconds()).thenReturn(0.99);
        routine.update();
        assertEquals(4, follower.paths.size());
        when(hiveTimer.seconds()).thenReturn(1.0);
        routine.update();
        assertEquals(5, follower.paths.size());
        assertEquals(0, FieldPoses.TwoTip.REAR_FLOWER_LINEUP.distance(follower.paths.get(4).endPose()), 1e-6);
        verify(robot.outtake).setTargetCell(TurretAim.Cell.FAR);
        follower.busy = false;
        routine.update();
        verify(robot.intake).stopCollecting();
    }

    @Test public void twoTipPlusLatchesOnlyStartingSideTagsWhileDriving() throws Exception {
        for (AutoCatalog.Entry route : AutoCatalog.ENTRIES) {
            if (!route.config.name.equals("Two Tip Plus")) continue;
            boolean red = route.config.alliance == Alliance.RED;
            Robot robot = mockRobot();
            TwoTipRoutine routine = createCompetitionRoutineAt(robot, route.config, true, "APPROACH_SIDE_FLOWER");
            setRunStartSideHiveCheck(routine); // the Garden check saw the tip
            StallProtectedPathAction approach = mock(StallProtectedPathAction.class);
            when(approach.result()).thenReturn(Action.Result.SUCCEEDED);
            Field field = TwoTipRoutine.class.getDeclaredField("sideFlowerApproach");
            field.setAccessible(true);
            field.set(routine, approach);
            finishFlowerCollection(routine, Action.Result.SUCCEEDED);
            follower.pose = FieldPoses.forAlliance(FieldPoses.ThreeTip.SIDE_FLOWER, route.config.alliance);
            follower.paths.clear();
            routine.update();
            routine.update();
            TurretAim.Cell cell = red ? TurretAim.Cell.CLOSE : TurretAim.Cell.FAR;
            verify(robot.outtake).setTargetCell(cell);

            ElapsedTime hiveTimer = mock(ElapsedTime.class);
            replaceHiveWaitTimer(routine, hiveTimer);
            int otherCellId = red ? 5 : 13;
            when(robot.vision.hasHuskyLensTag(otherCellId)).thenReturn(true);
            routine.update();
            verify(robot.vision, never()).hasHuskyLensTag(otherCellId);
            verify(hiveTimer, never()).reset();

            int matchingId = red ? 12 : 4;
            when(robot.vision.hasHuskyLensTag(matchingId)).thenReturn(true);
            routine.update();
            assertEquals(1, follower.paths.size());
            when(robot.vision.hasHuskyLensTag(matchingId)).thenReturn(false);
            follower.busy = false;
            routine.update();

            assertEquals(2, follower.paths.size());
            Path returnPath = follower.paths.get(1);
            assertEquals(0, follower.paths.get(0).endPose().distance(returnPath.get(0)), 1e-6);
            Pose end = returnPath.endPose();
            assertEquals(route.config.startPose.x(), end.x(), 1e-6);
            double wallDistance = red ? end.y() : FieldLandmarks.FIELD_SIZE_INCHES - end.y();
            assertEquals(3.0, wallDistance - RobotGeometry.robotHalfLength, 1e-6);
            assertEquals(route.config.startPose.heading(), end.heading(), 1e-6);
            verify(robot.outtake, never()).setTargetCell(cell.opposite());
        }
    }

    @Test public void twoTipPlusReturnsClearTheHiveFrame() {
        for (double stoppedShort : new double[] {0.0, 5.0, 20.0}) {
            Pose flower = FieldPoses.ThreeTip.SIDE_FLOWER;
            Pose contact = new Pose(flower.x() + stoppedShort, flower.y(), flower.heading());
            Pose check = TwoTipPaths.sideFlowerHiveCheckPose(contact, Alliance.RED);
            Path far = TwoTipPaths.toRearFlowerLineup(check, Alliance.RED);
            Path near = TwoTipPaths.sideFlowerCheckToStartSideShot(check, FieldPoses.RED_AUDIENCE_START, Alliance.RED);
            assertClearsHiveFrame(TwoTipPaths.sideFlowerToHiveCheck(contact, check), Alliance.RED);
            assertClearsHiveFrame(far, Alliance.RED);
            assertClearsHiveFrame(near, Alliance.RED);
        }
    }

    @Test public void bothTwoTipRoutesSelectTheirGardenShotAndContinueToTheOppositeFlower() throws Exception {
        for (AutoCatalog.Entry route : AutoCatalog.ENTRIES) {
            boolean plus = route.config.name.equals("Two Tip Plus");
            if (!plus && !route.config.name.equals("Two Tip")) continue;
            for (boolean fromSide : new boolean[] {true, false}) {
                TwoTipPaths.gardenHiveCheckFromSide = fromSide;
                try {
                    verifyGardenShot(route.config, plus, false);
                    verifyGardenShot(route.config, plus, true);
                } finally {
                    TwoTipPaths.gardenHiveCheckFromSide = true;
                }
            }
        }
    }

    private void verifyGardenShot(AutoConfig config, boolean plus, boolean tagSeen) throws Exception {
        boolean red = config.alliance == Alliance.RED;
        TurretAim.Cell startCell = red ? TurretAim.Cell.CLOSE : TurretAim.Cell.FAR;
        Robot robot = mockRobot();
        TwoTipRoutine routine = createCompetitionRoutineAt(robot, config, plus, "TO_GARDEN");
        int oppositeTag = red ? 8 : 16;
        int startTag = red ? 9 : 1;
        when(robot.vision.hasHuskyLensTag(startTag)).thenReturn(true);
        when(robot.vision.hasHuskyLensTag(oppositeTag)).thenReturn(true);
        StallProtectedPathAction approach = mock(StallProtectedPathAction.class);
        when(approach.result()).thenReturn(Action.Result.SUCCEEDED);
        Field approachField = TwoTipRoutine.class.getDeclaredField("gardenApproach");
        approachField.setAccessible(true);
        approachField.set(routine, approach);
        Action collected = mock(Action.class);
        when(collected.isFinished()).thenReturn(true);
        Field collectField = TwoTipRoutine.class.getDeclaredField("gardenCollect");
        collectField.setAccessible(true);
        collectField.set(routine, collected);
        Action gardenShot = mock(Action.class);
        when(gardenShot.result()).thenReturn(Action.Result.SUCCEEDED);
        Field shotField = TwoTipRoutine.class.getDeclaredField("shoot");
        shotField.setAccessible(true);
        Action liveShot = (Action) shotField.get(routine);

        follower.paths.clear();
        follower.pose = FieldPoses.forAlliance(FieldPoses.TwoTip.GARDEN, config.alliance);
        follower.busy = false;
        routine.update();
        verify(robot.outtake).setTargetCell(startCell.opposite());
        Pose checkSpot = TwoTipPaths.gardenHiveCheckPose(config.alliance, config.startSide);
        Pose farShot = TwoTipPaths.gardenOppositeShotPose(config.alliance, config.startSide);
        assertEquals(0, checkSpot.distance(follower.paths.get(0).endPose()), 1e-6);

        ElapsedTime timer = mock(ElapsedTime.class);
        replaceHiveWaitTimer(routine, timer);
        routine.update();
        verify(timer, never()).reset();
        verify(robot.vision, never()).hasHuskyLensTag(oppositeTag);
        when(robot.vision.hasHuskyLensTag(oppositeTag)).thenReturn(tagSeen);
        follower.busy = false;
        routine.update();
        if (!tagSeen) {
            when(timer.seconds()).thenReturn(0.99);
            routine.update();
            assertEquals(1, follower.paths.size());
            when(timer.seconds()).thenReturn(1.0);
            routine.update();
        }
        verify(timer, times(2)).reset(); // path end, then settled
        verify(robot.vision, never()).hasHuskyLensTag(startTag);
        Field runCheckField = TwoTipRoutine.class.getDeclaredField("runStartSideHiveCheck");
        runCheckField.setAccessible(true);
        assertEquals(tagSeen, runCheckField.getBoolean(routine)); // second check only after a tip
        assertEquals(Action.Result.READY, liveShot.result());
        routine.update();

        if (tagSeen && !TwoTipPaths.gardenHiveCheckFromSide) {
            // Old check spot is the opposite-side shot spot: the shot starts right there
            assertEquals(1, follower.paths.size());
            assertEquals(0, farShot.distance(checkSpot), 1e-6);
            verify(robot.outtake, never()).setTargetCell(startCell);
        } else {
            assertEquals(2, follower.paths.size());
            assertEquals(0, checkSpot.distance(follower.paths.get(1).get(0)), 1e-6);
            if (tagSeen) {
                // Tip seen: drive to the usual opposite-side shot, then shoot
                assertEquals(0, farShot.distance(follower.paths.get(1).endPose()), 1e-6);
                verify(robot.outtake, never()).setTargetCell(startCell);
            } else {
                Pose shotPose = follower.paths.get(1).endPose();
                assertEquals(config.startPose.x(), shotPose.x(), 1e-6);
                double wallDistance = red ? shotPose.y() : FieldLandmarks.FIELD_SIZE_INCHES - shotPose.y();
                assertEquals(3, wallDistance - RobotGeometry.robotHalfLength, 1e-6);
                verify(robot.outtake).setTargetCell(startCell);
            }
            assertEquals(Action.Result.READY, liveShot.result());
            follower.busy = false;
            routine.update();
        }
        assertEquals(Action.Result.RUNNING, liveShot.result());
        shotField.set(routine, gardenShot);
        routine.update();
        if (!tagSeen) {
            Pose facingFlower = FieldPoses.forAlliance(FieldPoses.TwoTip.REAR_FLOWER_FACING_WALL, config.alliance);
            assertEquals(0, facingFlower.distance(follower.paths.get(2).endPose()), 1e-6);
            // Arrives facing the Flower: no turn left at the line-up
            assertEquals(facingFlower.heading(), follower.paths.get(2).endPose().heading(), 1e-6);
            verify(robot.outtake, times(2)).setTargetCell(startCell.opposite());
            follower.busy = false;
            routine.update();
        }
        assertTrue(routine.state().contains("Turn toward rear Flower"));
        for (Path path : follower.paths) assertClearsHiveFrame(path, config.alliance);
    }

    private static void assertClearsHiveFrame(Path path, Alliance alliance) {
        double frameLeft = FieldLandmarks.FIELD_CENTER_INCHES - FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2;
        double frameRear = FieldLandmarks.FIELD_CENTER_INCHES + FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2;
        double frameNear = FieldLandmarks.FIELD_CENTER_INCHES - FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2;
        // Bound the rotating chassis by its half-diagonal.
        double radius = Math.hypot(RobotGeometry.robotHalfLength, RobotGeometry.robotHalfWidth);
        for (int sample = 0; sample <= 200; sample++) {
            Pose point = FieldPoses.forAlliance(path.get(sample / 200.0), alliance);
            assertTrue("Hive clearance at " + point, point.x() + radius < frameLeft
                    || point.y() - radius > frameRear || point.y() + radius < frameNear);
        }
    }

    private static void replaceHiveWaitTimer(TwoTipRoutine routine, ElapsedTime timer) throws Exception {
        Field field = TwoTipRoutine.class.getDeclaredField("hiveCheckWaitTimer");
        field.setAccessible(true);
        field.set(routine, timer);
    }

    private static void finishFlowerCollection(TwoTipRoutine routine, Action.Result result) throws Exception {
        Action collection = mock(Action.class);
        when(collection.isFinished()).thenReturn(true);
        when(collection.result()).thenReturn(result);
        Field field = TwoTipRoutine.class.getDeclaredField("flowerCollect");
        field.setAccessible(true);
        field.set(routine, collection);
    }

    @Test public void regularTwoTipBacksAwayFromTheEndWallOnlyWithAnIncompleteLoad() throws Exception {
        for (AutoCatalog.Entry route : AutoCatalog.ENTRIES) {
            boolean plus = route.config.name.equals("Two Tip Plus");
            if (!plus && !route.config.name.equals("Two Tip")) continue;
            for (boolean full : new boolean[]{false, true}) {
                Robot robot = mockRobot();
                when(robot.intake.spinner.isFull()).thenReturn(full);
                TwoTipRoutine routine = createCompetitionRoutineAt(robot, route.config, plus, "TO_FLOWER_INTAKE");
                StallProtectedPathAction approach = mock(StallProtectedPathAction.class);
                when(approach.result()).thenReturn(Action.Result.SUCCEEDED);
                Field approachField = TwoTipRoutine.class.getDeclaredField("flowerApproach");
                approachField.setAccessible(true);
                approachField.set(routine, approach);
                finishFlowerCollection(routine, full ? Action.Result.SUCCEEDED : Action.Result.TIMED_OUT);
                Pose start = FieldPoses.forAlliance(FieldPoses.TwoTip.REAR_FLOWER_INTAKE, route.config.alliance);
                follower.pose = start;
                follower.busy = false;
                follower.paths.clear();
                routine.update();
                routine.update();

                if (full) {
                    assertTrue(follower.paths.isEmpty());
                    assertTrue(routine.state().contains("Shoot rear Flower"));
                    routine.update();
                    verify(robot.outtake, never()).requestFire();
                } else {
                    assertEquals(1, follower.paths.size());
                    Pose end = follower.paths.get(0).endPose();
                    assertEquals(start.x(), end.x(), 1e-6);
                    assertEquals(start.y() + (route.config.alliance == Alliance.BLUE ? 2 : -2), end.y(), 1e-6);
                    assertTrue(routine.state().contains("Back up"));
                    verify(robot.intake.ramp).setRampUp();
                    verify(robot.intake).collect();
                    verify(robot.intake, never()).stopCollecting();
                    follower.busy = false;
                    routine.update();
                    assertTrue(routine.state().contains("Keep intaking after end-wall Flower backup"));
                    verify(robot.intake, never()).stopCollecting();
                    verify(robot.outtake, never()).requestFire();

                    Thread.sleep(650);
                    routine.update();
                    assertTrue(routine.state().contains("Shoot rear Flower"));
                    verify(robot.intake).stopCollecting();
                    routine.update();
                    verify(robot.outtake).requestFire();
                }
            }
        }
    }

    private Robot mockRobot() {
        Robot robot = mock(Robot.class);
        robot.intake = mock(Intake.class);
        robot.intake.ramp = mock(Ramp.class);
        robot.intake.spinner = mock(Spinner.class);
        robot.outtake = mock(Outtake.class);
        when(robot.outtake.isTurretSettledOnTarget(anyDouble())).thenReturn(true); // Hive checks: turret on target
        robot.vision = mock(Vision.class);
        return robot;
    }

    private static void setRunStartSideHiveCheck(TwoTipRoutine routine) throws Exception {
        Field field = TwoTipRoutine.class.getDeclaredField("runStartSideHiveCheck");
        field.setAccessible(true);
        field.setBoolean(routine, true);
    }

    private TwoTipRoutine createCompetitionRoutineAt(Robot robot, AutoConfig config, boolean plus, String state)
            throws Exception {
        TwoTipRoutine routine = new TwoTipRoutine(new AutoContext(config, follower, robot,
                AutoContext.Mode.COMPETITION), plus);
        routine.start();
        Field field = TwoTipRoutine.class.getDeclaredField("machine");
        field.setAccessible(true);
        StateMachine machine = (StateMachine) field.get(routine);
        for (Enum<?> candidate : ((Enum<?>) machine.getState()).getDeclaringClass().getEnumConstants()) {
            if (candidate.name().equals(state)) {
                machine.setState(candidate);
                return routine;
            }
        }
        throw new AssertionError("Unknown state " + state);
    }

    private AutoRoutine startPlusAtSideFlowerTransit(boolean rearShotTimedOut) throws Exception {
        AutoCatalog.Entry plus = AutoCatalog.ENTRIES.stream()
                .filter(candidate -> candidate.config.alliance == Alliance.RED
                        && candidate.config.name.equals("Two Tip Plus"))
                .findFirst().orElseThrow(AssertionError::new);
        AutoRoutine routine = plus.create(new AutoContext(plus.config, follower, null,
                AutoContext.Mode.PATH_TEST, aDown::get));
        routine.start();
        for (int step = 0; step < 20 && !routine.state().equals("Press A for Side Flower"); step++) {
            follower.busy = false;
            updateWithButton(routine, !aDown.get());
        }
        assertEquals("Press A for Side Flower", routine.state());
        assertEquals(4, follower.paths.size());

        if (rearShotTimedOut) {
            Action flowerShot = mock(Action.class);
            when(flowerShot.result()).thenReturn(Action.Result.TIMED_OUT);
            Field shotField = TwoTipRoutine.class.getDeclaredField("shoot");
            shotField.setAccessible(true);
            shotField.set(routine, flowerShot);
        }
        updateWithButton(routine, false);
        updateWithButton(routine, true);
        updateWithButton(routine, false);
        assertEquals(4, follower.paths.size());
        return routine;
    }

    private static void assertFlowerPose(Pose pose, double y, double headingDegrees) {
        assertEquals(46.75, pose.x(), 1e-6);
        assertEquals(y, pose.y(), 1e-6);
        double headingError = Math.IEEEremainder(Math.toDegrees(pose.heading()) - headingDegrees, 360);
        assertEquals(0, headingError, 1e-6);
    }

    private AutoRoutine createRoutine(AutoContext.Mode mode) {
        return entry.create(new AutoContext(entry.config, follower, null, mode, aDown::get));
    }

    private void updateWithButton(AutoRoutine routine, boolean pressed) {
        aDown.set(pressed);
        routine.update();
    }

    private static final class TestFollower extends Follower {
        private final List<Path> paths = new ArrayList<>();
        private int turnCommands;
        private int stopCommands;
        private boolean busy;
        private double completion = 1; // follow() puts the robot at the path's end
        private Pose pose = Pose.zero();

        TestFollower() {
            super(null, (Drivetrain) Proxy.newProxyInstance(Drivetrain.class.getClassLoader(),
                    new Class<?>[] {Drivetrain.class}, (proxy, method, args) -> null), null);
        }
        @Override public void follow(Path path) {
            paths.add(path);
            busy = true;
            pose = path.endPose();
        }
        @Override public void hold(Pose pose) { turnCommands++; this.pose = pose; }
        @Override public Pose pose() { return pose; }
        @Override public Velocity velocity() { return null; } // stopped, for the Hive check settle
        @Override public boolean isBusy() { return busy; }
        @Override public double remainingDistance() { return 10; }
        @Override public double completion() { return completion; }
        @Override public void stop() { stopCommands++; busy = false; }
    }
}
