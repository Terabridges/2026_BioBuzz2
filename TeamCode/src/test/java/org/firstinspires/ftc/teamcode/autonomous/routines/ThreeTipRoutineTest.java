package org.firstinspires.ftc.teamcode.autonomous.routines;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;
import static org.mockito.Mockito.when;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoCatalog;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoMenu;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.ParkSpot;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.paths.StallProtectedPathAction;
import org.firstinspires.ftc.teamcode.autonomous.paths.ThreeTipPaths;
import org.firstinspires.ftc.teamcode.autonomous.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.config.RobotGeometry;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim.Cell;
import org.mockito.Mockito.*;
import org.junit.Before;
import org.junit.Test;

public class ThreeTipRoutineTest {
    private final TestFollower follower = new TestFollower();
    private final AtomicBoolean aDown = new AtomicBoolean();
    private AutoCatalog.Entry closeEntry;
    private AutoCatalog.Entry farEntry;

    @Before
    public void setup() {
        closeEntry = AutoCatalog.ENTRIES.stream()
                .filter(candidate -> candidate.config.alliance == Alliance.RED)
                .filter(candidate -> candidate.config.name.equals("Three Tip"))
                .findFirst().orElseThrow(() -> new AssertionError("Three Tip routine not found in catalog"));
        farEntry = AutoCatalog.ENTRIES.stream()
                .filter(candidate -> candidate.config.alliance == Alliance.RED)
                .filter(candidate -> candidate.config.name.equals("Three Tip (Delayed Start)"))
                .findFirst().orElseThrow(() -> new AssertionError("Three Tip (Delayed Start) routine not found in catalog"));

        follower.paths.clear();
        follower.stopCommands = 0;
        follower.turnCommands = 0;
    }

    @Test
    public void testHardwareIsRequired() {
        assertTrue("Audience Three Tip should require robot hardware", closeEntry.requiresRobot);
        assertTrue("Rear Three Tip should require robot hardware", farEntry.requiresRobot);
    }

    @Test
    public void testAudienceSidePaths_PrintsPathSequence() {
        System.out.println("=== RUNNING AUDIENCE (CLOSE) PATH TEST ===");
        AutoRoutine routine = closeEntry.create(
                new AutoContext(closeEntry.config, follower, null, AutoContext.Mode.PATH_TEST, aDown::get));

        routine.start();
        for (int step = 0; step < 30 && !routine.isFinished(); step++) {
            follower.busy = false;
            updateWithButton(routine, false);
            updateWithButton(routine, true);
        }

        // Path Test drives the tags-seen route: Side Flower line-up, approach, check, start-side shot, Garden,
        // start-side shot, park
        assertEquals("Red Audience should execute all 7 paths", 7, follower.paths.size());
        assertPose(TwoTipPaths.sideFlowerLineup(Alliance.RED), follower.paths.get(0).endPose());
        assertPose(FieldPoses.ThreeTip.SIDE_FLOWER, follower.paths.get(1).endPose());
        assertPose(redStartSideShot(), follower.paths.get(3).endPose());
        assertPose(ThreeTipPaths.redAudienceGarden(), follower.paths.get(4).endPose());
        assertPose(redStartSideShot(), follower.paths.get(5).endPose());
        assertRedPark(follower.paths.get(6));
        assertEquals(0, follower.turnCommands);
        assertEquals(AutoRoutine.Result.SUCCEEDED, routine.result());
        System.out.println("==========================================\n");
    }

    @Test
    public void testRearSidePaths_PrintsPathSequence() {
        System.out.println("=== RUNNING REAR (FAR) PATH TEST ===");
        AutoRoutine routine = farEntry.create(
                new AutoContext(farEntry.config, follower, null, AutoContext.Mode.PATH_TEST, aDown::get));

        routine.start();
        for (int step = 0; step < 35 && !routine.isFinished(); step++) {
            follower.busy = false;
            updateWithButton(routine, false);
            updateWithButton(routine, true);
        }

        String[] labels = {
                "1. farStartToRearFlower",
                "2. farRearFlowerToGarden",
                "3. farGardenToSideFlower",
                "4. farSideFlowerToShoot",
                "5. farShootToPark"
        };
        for (int i = 0; i < follower.paths.size(); i++) {
            System.out.println(i < labels.length ? labels[i] : "Path " + (i + 1));
            printPath(follower.paths.get(i));
        }

        assertEquals("Rear side should execute all 5 paths", 5, follower.paths.size());
        assertEquals(1, follower.turnCommands);
        assertEquals(AutoRoutine.Result.SUCCEEDED, routine.result());
        System.out.println("====================================\n");
    }

    @Test
    public void testWaitsForHiveTipped_BlocksProgressionUntilTrue() {
        System.out.println("=== RUNNING WAIT FOR HIVE TEST ===");

        // USE THE CATALOG CONFIG instead of a new one, so requiresRobot = true is preserved!
        AutoConfig config = farEntry.config;

        Robot mockRobot = createMockRobot();

        // 2. Simulate HuskyLens NOT seeing the tag initially
        when(mockRobot.vision.hasHuskyLensTag()).thenReturn(false);

        // Pass the mockRobot and the proper config
        AutoRoutine routine = new ThreeTipRoutine(
                new AutoContext(config, follower, mockRobot, AutoContext.Mode.COMPETITION, aDown::get));

        routine.start();
        routine.update(); // Update 1: Reads vision (false), stays in wait state

        assertTrue("Routine should block at WAIT_FOR_HIVE_PRELOAD",
                routine.state().contains("Waiting for hive tip"));
        System.out.println("State before tipped: " + routine.state());

        // 3. Simulate HuskyLens detecting the tag
        when(mockRobot.vision.hasHuskyLensTag()).thenReturn(true);

        routine.update(); // Update 2: Reads vision (true), transitions to SHOOT_PRELOAD

        assertFalse("Routine should advance past the wait state once tipped",
                routine.state().contains("Waiting for hive tip"));
        System.out.println("State after tipped: " + routine.state());

        routine.stop();
        System.out.println("==================================\n");
    }

    @Test
    public void testHiveWaitTimeoutFallback_UsesAdjustedMenuWait() throws Exception {
        System.out.println("=== RUNNING HIVE WAIT TIMEOUT FALLBACK TEST ===");
        Robot mockRobot = createMockRobot();
        when(mockRobot.vision.hasHuskyLensTag()).thenReturn(false);

        AutoMenu menu = new AutoMenu(AutoCatalog.ENTRIES);
        menu.move(1); // Red
        menu.enter();
        menu.move(1); // Rear
        menu.enter();
        menu.move(-1); // Three Tip (Delayed Start)
        menu.enter();
        assertEquals(farEntry, menu.selected());
        assertEquals(1, menu.selectedConfig().maxHiveWaitSeconds);
        menu.adjustWait(1);
        menu.back();
        assertFalse(menu.isRoutineConfirmed());
        menu.adjustWait(1);
        assertEquals(2, menu.selectedConfig().maxHiveWaitSeconds);

        AutoRoutine routine = menu.selected().create(
                new AutoContext(menu.selectedConfig(), follower, mockRobot, AutoContext.Mode.COMPETITION, aDown::get));

        routine.start();
        routine.update();
        assertTrue("Should initially block waiting for hive",
                routine.state().contains("Waiting for hive tip"));

        setElapsedSeconds(routine, "waitTimer", 1.0);
        routine.update();
        assertTrue(routine.state().contains("Waiting for hive tip"));

        setElapsedSeconds(routine, "waitTimer", 2.1);
        routine.update();

        assertFalse("Should fall back and advance past the adjusted hive wait",
                routine.state().contains("Waiting for hive tip"));
        System.out.println("State after adjusted hive timeout: " + routine.state());
        routine.stop();
        System.out.println("===============================================\n");
    }

    @Test
    public void testRedAudiencePreloadTimeout_ContinuesToSideFlower() throws Exception {
        follower.pose = closeEntry.config.startPose;
        Robot mockRobot = createMockRobot();
        when(mockRobot.vision.hasHuskyLensTag()).thenReturn(true);

        AutoRoutine routine = new ThreeTipRoutine(
                new AutoContext(closeEntry.config, follower, mockRobot, AutoContext.Mode.COMPETITION, aDown::get));

        routine.start();
        Action timedOutShoot = mock(Action.class);
        when(timedOutShoot.result()).thenReturn(Action.Result.TIMED_OUT);
        setField(routine, "preloadShot", timedOutShoot);

        routine.update();
        assertEquals(AutoRoutine.Result.RUNNING, routine.result());
        assertTrue(routine.state().contains("Side Flower"));
        verify(mockRobot.intake).collect();
    }

    @Test
    public void redAudienceWaitsForAudienceTagsThenPicksTheGardenOrPark() throws Exception {
        assertEquals(AutoConfig.THREE_TIP_HIVE_CHECK_SECONDS, closeEntry.config.maxHiveWaitSeconds);
        assertFalse(closeEntry.config.hasPartnerWait());
        runRedAudienceWithHiveResult(false);
        runRedAudienceWithHiveResult(true);
    }

    private void runRedAudienceWithHiveResult(boolean sideFlowerTag) throws Exception {
        follower.paths.clear();
        follower.pose = closeEntry.config.startPose;
        Robot robot = createMockRobot();
        AutoRoutine routine = closeEntry.create(
                new AutoContext(closeEntry.config, follower, robot, AutoContext.Mode.COMPETITION));
        Action shot = mock(Action.class);
        when(shot.result()).thenReturn(Action.Result.SUCCEEDED);
        setField(routine, "preloadShot", shot);
        setField(routine, "shoot", shot);
        setField(routine, "sideFlowerShot", shot);
        setField(routine, "startSideGardenShot", shot);
        Action collection = mock(Action.class);
        when(collection.isFinished()).thenReturn(true);
        when(collection.result()).thenReturn(Action.Result.SUCCEEDED);
        setField(routine, "flowerCollect", collection);
        setField(routine, "gardenCollect", collection);

        routine.start();
        routine.update();
        // Line up with the ramp up (like Two Tip Plus), lower it, then creep in
        assertPose(TwoTipPaths.sideFlowerLineup(Alliance.RED), follower.paths.get(0).endPose());
        verify(robot.intake.ramp, never()).setRampDown();
        follower.busy = false;
        routine.update();
        assertTrue(routine.state().contains("Lower ramp"));
        verify(robot.intake.ramp).setRampDown();
        routine.update();
        assertEquals(1, follower.paths.size());
        setElapsedSeconds(routine, "rampTimer", TwoTipRoutine.RAMP_LOWER_SECONDS + 0.01);
        routine.update();
        assertPose(FieldPoses.ThreeTip.SIDE_FLOWER, follower.paths.get(1).endPose());
        follower.busy = false;
        routine.update();
        Pose checkPose = follower.paths.get(2).endPose();
        assertEquals(FieldPoses.ThreeTip.SIDE_FLOWER.x() + 18, checkPose.x(), 1e-6);
        assertEquals(FieldPoses.ThreeTip.SIDE_FLOWER.y() - 3, checkPose.y(), 1e-6);
        finishRedAudienceHiveCheck(routine, robot, sideFlowerTag, AutoConfig.THREE_TIP_HIVE_CHECK_SECONDS);
        // Same shot spots as Two Tip Plus
        assertPose(sideFlowerTag ? redStartSideShot() : FieldPoses.TwoTip.REAR_FLOWER_LINEUP,
                follower.paths.get(3).endPose());
        follower.busy = false;
        routine.update();
        assertTrue(routine.state().contains("Shoot Side Flower"));
        routine.update();
        if (sideFlowerTag) {
            // Audience Cell up: Garden, then shoot it at the start side too
            // 2 in. deeper toward the side wall than Two Tip Plus's Garden
            assertPose(ThreeTipPaths.redAudienceGarden(), follower.paths.get(4).endPose());
            assertEquals(FieldPoses.ThreeTip.GARDEN.x() - 2, follower.paths.get(4).endPose().x(), 1e-6);
            // Curves into the corner through Two Tip Plus's Garden control point, not a straight line
            Pose gardenMid = follower.paths.get(4).get(0.5);
            Pose lineMid = new Pose((redStartSideShot().x() + FieldPoses.ThreeTip.GARDEN.x()) / 2,
                    (redStartSideShot().y() + FieldPoses.ThreeTip.GARDEN.y()) / 2, 0);
            assertTrue("Garden path should curve", gardenMid.distance(lineMid) > 3);
            follower.busy = false;
            routine.update();
            assertPose(redStartSideShot(), follower.paths.get(5).endPose());
            follower.busy = false;
            routine.update();
            assertTrue(routine.state().contains("Shoot Garden before Park"));
            routine.update();
            routine.update();
            assertEquals(7, follower.paths.size());
        } else {
            // Timed out: shot the opposite Cell, straight to park (no Garden)
            routine.update();
            assertEquals(5, follower.paths.size());
        }
        assertRedPark(follower.paths.get(follower.paths.size() - 1));
        assertPathsClearHiveFrame(follower.paths);
        verify(robot.outtake, times(1)).setTargetCell(Cell.CLOSE);
        verify(robot.outtake, times(sideFlowerTag ? 0 : 1)).setTargetCell(Cell.FAR);
    }

    private Pose redStartSideShot() {
        return new Pose(closeEntry.config.startPose.x(), RobotGeometry.robotHalfLength + 3,
                closeEntry.config.startPose.heading());
    }

    private void finishRedAudienceHiveCheck(AutoRoutine routine, Robot robot, boolean tagSeen, double timeout)
            throws Exception {
        int pathCount = follower.paths.size();
        // This tag belongs to the opposite Cell and may be present throughout the check.
        when(robot.vision.hasHuskyLensTag(5)).thenReturn(true);
        when(robot.vision.hasHuskyLensTag(12)).thenReturn(tagSeen);
        routine.update();
        assertEquals(pathCount, follower.paths.size());
        when(robot.vision.hasHuskyLensTag(12)).thenReturn(false);
        follower.busy = false;
        routine.update();
        if (!tagSeen) {
            setElapsedSeconds(routine, "waitTimer", timeout - 0.1);
            routine.update();
            assertEquals(pathCount, follower.paths.size());
            setElapsedSeconds(routine, "waitTimer", timeout);
            routine.update();
        }
        assertEquals(pathCount + 1, follower.paths.size());
        verify(robot.vision, never()).hasHuskyLensTag(5);
    }

    private static void assertPathsClearHiveFrame(List<Path> paths) {
        double frameLeft = FieldLandmarks.FIELD_CENTER_INCHES - FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2;
        double frameNear = FieldLandmarks.FIELD_CENTER_INCHES - FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2;
        double frameRear = FieldLandmarks.FIELD_CENTER_INCHES + FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2;
        double chassisRadius = Math.hypot(RobotGeometry.robotHalfLength, RobotGeometry.robotHalfWidth);
        for (Path path : paths) {
            for (int sample = 0; sample <= 100; sample++) {
                Pose point = path.get(sample / 100.0);
                assertTrue("Hive clearance at " + point, point.x() + chassisRadius < frameLeft
                        || point.y() + chassisRadius < frameNear || point.y() - chassisRadius > frameRear);
            }
        }
    }

    @Test
    public void testPathStallTimeout_RecoversIntoCollectionAndHiveWait() throws Exception {
        System.out.println("=== RUNNING PATH STALL RECOVERY TEST ===");
        Robot mockRobot = createMockRobot();
        when(mockRobot.vision.hasHuskyLensTag()).thenReturn(true);

        AutoMenu menu = new AutoMenu(AutoCatalog.ENTRIES);
        menu.enter(); // Blue
        menu.move(1);
        menu.enter(); // Rear (Blue's mirror of Red audience: Two Tip Plus first)
        menu.move(1); // Three Tip
        menu.enter();
        assertEquals(blueCounterpart(closeEntry), menu.selected());
        // Blue rear mirrors Red audience: the D-pad wait is the Hive check timeout, no partner wait
        assertEquals(AutoConfig.THREE_TIP_HIVE_CHECK_SECONDS, menu.selectedConfig().maxHiveWaitSeconds);
        assertFalse(menu.selectedConfig().hasPartnerWait());
        menu.adjustWait(1);
        assertEquals(AutoConfig.THREE_TIP_HIVE_CHECK_SECONDS + 1, menu.selectedConfig().maxHiveWaitSeconds);

        // The Garden-first route (detection off) with a partner wait still recovers from a stalled path
        AutoConfig config = menu.selectedConfig().withHiveDetectionEnabled(false).withPartnerWaitSeconds(5);
        AutoRoutine routine = menu.selected().create(
                new AutoContext(config, follower, mockRobot, AutoContext.Mode.COMPETITION, aDown::get));

        // Mock shoot as immediately succeeded so we quickly reach TO_GARDEN
        Action instantShoot = mock(Action.class);
        when(instantShoot.result()).thenReturn(Action.Result.SUCCEEDED);
        setField(routine, "shoot", instantShoot);
        setField(routine, "preloadShot", instantShoot);

        routine.start();
        routine.update(); // WAIT_FOR_HIVE_PRELOAD -> SHOOT_PRELOAD
        routine.update(); // SHOOT_PRELOAD -> TO_GARDEN (Alliance wait moved to AFTER garden approach)

        // Simulate StallProtectedPathAction timing out (e.g., pinned against wall/robot)
        StallProtectedPathAction stalledGarden = mock(StallProtectedPathAction.class);
        when(stalledGarden.result()).thenReturn(Action.Result.TIMED_OUT);
        setField(routine, "gardenApproach", stalledGarden);

        // Mock gardenCollect as finished so canLeaveIntakePath proceeds immediately
        Action instantCollect = mock(Action.class);
        when(instantCollect.isFinished()).thenReturn(true);
        setField(routine, "gardenCollect", instantCollect);

        routine.update(); // Should recover from path TIMED_OUT and advance to WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN

        assertFalse("Routine should not abort on a stalled path", routine.isFinished());
        assertTrue("Routine should recover into garden alliance/hive wait",
                routine.state().contains("Garden: Alliance"));

        setElapsedSeconds(routine, "allianceTimer", 4.5);
        routine.update();
        assertTrue(routine.state().contains("Garden: Alliance"));

        setElapsedSeconds(routine, "allianceTimer", 5.1);
        routine.update();
        assertTrue(routine.state().contains("Shoot Garden"));

        System.out.println("State after path stall recovery: " + routine.state());
        routine.stop();
        System.out.println("=========================================\n");
    }
    @Test
    public void testCloseSide_AllScenariosMatrix() throws Exception {
        System.out.println("=== RUNNING CLOSE 3-TIP SCENARIO MATRIX (8 Permutations) ===");
        // Garden-first route (detection off) with a partner wait
        runStateMatrix(blueCounterpart(closeEntry).config.withHiveDetectionEnabled(false).withPartnerWaitSeconds(4));
        System.out.println("==============================================================\n");
    }

    @Test
    public void testFarSide_AllScenariosMatrix() throws Exception {
        System.out.println("=== RUNNING FAR 3-TIP SCENARIO MATRIX (8 Permutations) ===");
        runStateMatrix(farEntry.config);
        runStateMatrix(blueCounterpart(farEntry).config);
        System.out.println("============================================================\n");
    }

    // --- Matrix Runner & Simulator ---

    private void runStateMatrix(AutoConfig config) throws Exception {
        boolean[] bools = {true, false};

        for (boolean visionSuccess : bools) {
            for (boolean pathSuccess : bools) {
                for (boolean shotSuccess : bools) {
                    String scenarioLabel = String.format("[Vision: %-5b | Paths: %-5b | Shots: %-5b]",
                            visionSuccess, pathSuccess, shotSuccess);

                    simulateScenario(config, scenarioLabel, visionSuccess, pathSuccess, shotSuccess);
                }
            }
        }
    }

    private void simulateScenario(AutoConfig config, String label, boolean vis, boolean path, boolean shot) throws Exception {
        follower.pose = config.startPose;
        // Use deep stubs so nested calls like mockRobot.intake.ramp.setRampDown() don't return null and crash
        Robot mockRobot = createMockRobot();
        when(mockRobot.vision.hasHuskyLensTag()).thenReturn(vis);

        AutoRoutine routine = new ThreeTipRoutine(
                new AutoContext(config.withMaxHiveWaitSeconds(5), follower, mockRobot,
                        AutoContext.Mode.COMPETITION, aDown::get));

        routine.start();

        // 1. Swap internal Actions with mocks reflecting the scenario's conditions
        Action mockShoot = mock(Action.class);
        when(mockShoot.result()).thenReturn(shot ? Action.Result.SUCCEEDED : Action.Result.TIMED_OUT);
        when(mockShoot.isFinished()).thenReturn(true);
        setField(routine, "shoot", mockShoot);
        setField(routine, "sideFlowerShot", mockShoot);
        setField(routine, "startSideGardenShot", mockShoot);
        setField(routine, "preloadShot", mockShoot);

        StallProtectedPathAction mockPath = mock(StallProtectedPathAction.class);
        when(mockPath.result()).thenReturn(path ? Action.Result.SUCCEEDED : Action.Result.TIMED_OUT);
        when(mockPath.isFinished()).thenReturn(true);

        if (config.redRouteSide() == StartSide.REAR) {
            setField(routine, "farRearFlowerApproach", mockPath);
        }
        setField(routine, "gardenApproach", mockPath);
        setField(routine, "sideFlowerApproach", mockPath);

        Action mockCollect = mock(Action.class);
        when(mockCollect.isFinished()).thenReturn(true);
        setField(routine, "gardenCollect", mockCollect);
        setField(routine, "flowerCollect", mockCollect);

        // 2. Extract StateMachine to monitor exact Enum transitions
        java.lang.reflect.Field machineField = routine.getClass().getDeclaredField("machine");
        machineField.setAccessible(true);
        com.sfdev.assembly.state.StateMachine machine = (com.sfdev.assembly.state.StateMachine) machineField.get(routine);
        java.lang.reflect.Field flowerRampField = routine.getClass().getDeclaredField("flowerRamp");
        flowerRampField.setAccessible(true);
        FlowerRamp flowerRamp = (FlowerRamp) flowerRampField.get(routine);

        // 3. Pump the state machine until it terminates
        List<String> flow = new ArrayList<>();
        String lastState = "";
        int steps = 0;

        while (!routine.isFinished() && steps < 100) {
            String currentState = machine.getState().toString();
            if (!currentState.equals(lastState)) {
                flow.add(currentState);
                lastState = currentState;
            }

            follower.busy = false; // Instantly complete standard follower.follow() paths

            // Resolve time-gated transitions dynamically
            if (!vis && currentState.startsWith("WAIT_FOR_HIVE")) {
                setElapsedSeconds(routine, "waitTimer", 5.1); // Fast-forward hive timeout
            }
            if (currentState.equals("WAIT_FOR_ALLIANCE_AND_HIVE_GARDEN")) {
                setElapsedSeconds(routine, "allianceTimer", 4.1); // Fast-forward partner timeout
                if (!vis) {
                    setElapsedSeconds(routine, "waitTimer", 5.1); // Fast-forward hive timeout at the same time
                }
            }
            if (currentState.equals("TURN_TO_SIDE_FLOWER")) {
                // Fulfill atTurnTarget requirement
                Pose target = FieldPoses.forAlliance(FieldPoses.ThreeTip.AUDIENCE_FLOWER_FACING_WALL,
                        config.alliance);
                follower.hold(new Pose(0, 0, target.heading()));
            }
            if (currentState.equals("TO_PARK") && flowerRamp.isRaisePending()) {
                setElapsedSeconds(flowerRamp, "raiseTimer", 1.1); // past both the 0.5 s and path-start waits
            }

            routine.update();
            steps++;
        }

        // 4. Assert and Print
        AutoRoutine.Result expectedResult = shot ? AutoRoutine.Result.SUCCEEDED : AutoRoutine.Result.TIMED_OUT;
        assertEquals("Routine should complete correctly based on shot success", expectedResult, routine.result());
        assertTrue("Routine should attempt the side Flower shot before parking", flow.contains("SHOOT_SIDE_FLOWER"));
        Cell preloadCell = config.startSide == StartSide.REAR ? Cell.FAR : Cell.CLOSE;
        verify(mockRobot.outtake).enableShooting(config.alliance, preloadCell);
        verify(mockRobot.outtake, never()).setTargetCell(preloadCell);
        if (config.redRouteSide() == StartSide.REAR) {
            verify(mockRobot.outtake).setTargetCell(preloadCell.opposite());
        } else {
            verify(mockRobot.outtake, never()).setTargetCell(preloadCell.opposite());
        }

        System.out.println("Scenario " + label + " -> " + routine.result());
        System.out.println("  Flow: " + String.join(" -> ", flow));
        System.out.println();
    }

    @Test public void menuListsTwoTipPlusThenThreeTipFirstAndParksAtTheAllianceDefault() {
        for (Alliance alliance : Alliance.values()) {
            StartSide side = alliance == Alliance.RED ? StartSide.AUDIENCE : StartSide.REAR;
            List<String> names = new ArrayList<>();
            for (AutoCatalog.Entry entry : AutoCatalog.ENTRIES) {
                if (entry.config.alliance == alliance && entry.config.startSide == side) names.add(entry.config.name);
                if (entry.config.alliance == alliance) {
                    assertEquals(alliance == Alliance.RED ? ParkSpot.BOTTOM : ParkSpot.TOP, entry.config.parkSpot);
                }
            }
            assertEquals(java.util.Arrays.asList("Two Tip Plus", "Three Tip", "Park Only", "Preload + Park",
                    "Two Tip"), names);
        }
    }

    @Test public void blueScoringPathsRotateRedGeometryAndHeadings() {
        for (AutoCatalog.Entry red : AutoCatalog.ENTRIES) {
            if (red.config.alliance != Alliance.RED || !red.requiresRobot) continue;
            List<Path> redPaths = runPathTest(red);
            List<Path> bluePaths = runPathTest(blueCounterpart(red));
            assertFalse(redPaths.isEmpty());
            assertEquals(redPaths.size(), bluePaths.size());
            if (red.config.name.equals("Two Tip Plus")) {
                // Garden, Hive check spot, opposite-side shot spot, rear Flower, Side Flower line-up, ...
                assertEquals(9, redPaths.size());
                assertEquals(26, redPaths.get(4).endPose().x(), 1e-6);
                assertEquals(0, FieldPoses.ThreeTip.SIDE_FLOWER.distance(redPaths.get(5).endPose()), 1e-6);
                assertEquals(0, FieldPoses.TwoTip.REAR_FLOWER_LINEUP.distance(redPaths.get(7).endPose()), 1e-6);
                Pose park = redPaths.get(8).endPose();
                assertEquals(12, park.x(), 1e-6);
                assertEquals(106.75, park.y(), 1e-6);
            }
            for (int i = 0; i < redPaths.size(); i++) {
                for (int sample = 0; sample <= 20; sample++) {
                    double t = sample / 20.0;
                    Path redPath = redPaths.get(i);
                    Path bluePath = bluePaths.get(i);
                    Pose expected = FieldPoses.rotateForOppositeAlliance(redPath.get(t));
                    String message = red.config.selectionLabel() + ", path " + i + " at t=" + t;
                    assertEquals(message, 0, expected.distance(bluePath.get(t)), 1e-6);
                    double headingError = bluePath.heading(t) - redPath.heading(t) - Math.PI;
                    assertEquals(message, 0, Math.IEEEremainder(headingError, 2 * Math.PI), 1e-6);
                }
            }
        }
    }

    private List<Path> runPathTest(AutoCatalog.Entry entry) {
        return runPathTest(entry, entry.config);
    }

    @Test public void detectionOffUsesTheDirectTwoTipShotsAndGardenFirstThreeTip() {
        AutoCatalog.Entry plus = AutoCatalog.ENTRIES.stream()
                .filter(candidate -> candidate.config.alliance == Alliance.RED
                        && candidate.config.name.equals("Two Tip Plus"))
                .findFirst().orElseThrow(AssertionError::new);
        for (AutoCatalog.Entry route : new AutoCatalog.Entry[]{plus, blueCounterpart(plus)}) {
            AutoConfig config = route.config.withHiveDetectionEnabled(false);
            List<Path> paths = runPathTest(route, config);
            assertEquals(7, paths.size());
            Pose oppositeShot = FieldPoses.forAlliance(FieldPoses.TwoTip.REAR_FLOWER_LINEUP, config.alliance);
            assertPose(oppositeShot, paths.get(1).endPose());
            assertPose(oppositeShot, paths.get(5).endPose());
            assertPose(paths.get(4).endPose(), paths.get(5).get(0));
        }

        AutoConfig config = closeEntry.config.withHiveDetectionEnabled(false);
        List<Path> paths = runPathTest(closeEntry, config);
        assertEquals(4, paths.size());
        assertFalse(config.hasPartnerWait()); // Red Three Tip: no partner wait since 2026-12-10
        assertPose(FieldPoses.ThreeTip.GARDEN, paths.get(0).endPose());
        assertPose(FieldPoses.ThreeTip.SIDE_FLOWER, paths.get(1).endPose());
    }

    @Test public void detectionTogglePersistsAcrossSelectionsAndBypassesDelayedPreloadWait() {
        AutoMenu menu = new AutoMenu(AutoCatalog.ENTRIES);
        assertTrue(menu.isHiveDetectionEnabled()); // on by default
        assertTrue(menu.selectedConfig().hiveDetectionEnabled);
        menu.toggleHiveDetection();
        menu.move(1); // Red
        menu.enter();
        menu.move(1); // Rear
        menu.enter();
        menu.move(-1); // Three Tip (Delayed Start)
        menu.enter();
        assertEquals(farEntry, menu.selected());
        assertFalse(menu.selectedConfig().hasHiveWait());
        menu.cycleParkSpot();
        assertFalse(menu.selectedConfig().hiveDetectionEnabled);
        menu.toggleHiveDetection();
        assertTrue(menu.selectedConfig().hasHiveWait());
        menu.toggleHiveDetection();

        for (AutoCatalog.Entry route : AutoCatalog.ENTRIES) {
            if (!route.config.hasHiveWait()) continue;
            Robot robot = createMockRobot();
            AutoContext context = new AutoContext(route.config.withHiveDetectionEnabled(false),
                    follower, robot, AutoContext.Mode.COMPETITION);
            AutoRoutine routine = route.create(context);
            routine.start();
            routine.update();
            assertTrue(routine.state().contains("Shoot preload"));
            verifyNoInteractions(robot.vision);
        }
        menu.reset();
        assertTrue(menu.isHiveDetectionEnabled());
    }

    private List<Path> runPathTest(AutoCatalog.Entry entry, AutoConfig config) {
        follower.paths.clear();
        follower.pose = config.startPose;
        follower.busy = false;
        aDown.set(false);
        AutoRoutine routine = entry.create(new AutoContext(config, follower, null,
                AutoContext.Mode.PATH_TEST, aDown::get));
        routine.start();
        for (int step = 0; step < 40 && !routine.isFinished(); step++) {
            follower.busy = false;
            updateWithButton(routine, false);
            updateWithButton(routine, true);
        }
        assertEquals(entry.config.selectionLabel(), AutoRoutine.Result.SUCCEEDED, routine.result());
        return new ArrayList<>(follower.paths);
    }

    private static AutoCatalog.Entry blueCounterpart(AutoCatalog.Entry red) {
        return AutoCatalog.ENTRIES.stream()
                .filter(entry -> entry.config.alliance == Alliance.BLUE
                        && entry.config.startSide == red.config.startSide.opposite()
                        && entry.config.name.equals(red.config.name))
                .findFirst().orElseThrow(AssertionError::new);
    }

    // --- Reflection & Mock Helpers ---

    private Robot createMockRobot() {
        Robot mockRobot = mock(Robot.class);

        // I noticed your error output uses a lowercase '.vision.' package here,
        // so adjust the imports below to match your exact file structure!
        mockRobot.vision = mock(org.firstinspires.ftc.teamcode.subsystems.vision.Vision.class);
        mockRobot.intake = mock(org.firstinspires.ftc.teamcode.subsystems.intake.Intake.class);

        // Prevent NPEs on nested calls like robot.intake.ramp.setRampDown()
        mockRobot.intake.ramp = mock(org.firstinspires.ftc.teamcode.subsystems.intake.Ramp.class);

        mockRobot.outtake = mock(org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake.class);
        return mockRobot;
    }

    private static void setElapsedSeconds(Object target, String timerFieldName, double seconds) throws Exception {
        java.lang.reflect.Field timerField = target.getClass().getDeclaredField(timerFieldName);
        timerField.setAccessible(true);
        com.qualcomm.robotcore.util.ElapsedTime timer =
                (com.qualcomm.robotcore.util.ElapsedTime) timerField.get(target);

        java.lang.reflect.Field startField = null;
        for (java.lang.reflect.Field f : com.qualcomm.robotcore.util.ElapsedTime.class.getDeclaredFields()) {
            if (f.getType() == long.class && !java.lang.reflect.Modifier.isStatic(f.getModifiers())) {
                startField = f;
                break;
            }
        }
        if (startField == null) {
            throw new NoSuchFieldException("No non-static long timestamp field found on ElapsedTime");
        }
        startField.setAccessible(true);
        startField.setLong(timer, System.nanoTime() - (long) (seconds * 1_000_000_000L));
    }

    private static void setField(Object target, String fieldName, Object value) throws Exception {
        java.lang.reflect.Field field = target.getClass().getDeclaredField(fieldName);
        field.setAccessible(true);
        field.set(target, value);
    }

    private void printPath(Path path) {
        Pose start = path.get(0);
        Pose end = path.endPose();
        System.out.printf("  -> Start Pose: X=%.2f, Y=%.2f, Heading=%.2f deg%n",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        System.out.printf("  -> End Pose:   X=%.2f, Y=%.2f, Heading=%.2f deg%n",
                end.x(), end.y(), Math.toDegrees(end.heading()));
    }

    private static void assertRedPark(Path path) {
        Pose end = path.endPose();
        assertEquals(12.0, end.x(), 1e-6);
        assertEquals(106.75, end.y(), 1e-6);
        assertEquals(FieldPoses.RED_PARK.heading(), end.heading(), 1e-6);
    }

    private static void assertPose(Pose expected, Pose actual) {
        assertEquals(0, expected.distance(actual), 1e-6);
        assertEquals(0, Math.IEEEremainder(expected.heading() - actual.heading(), 2 * Math.PI), 1e-6);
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

        @Override public void hold(Pose p) {
            turnCommands++;
            this.pose = p;
        }

        @Override public Pose pose() { return pose; }
        @Override public boolean isBusy() { return busy; }
        @Override public double remainingDistance() { return 10; }
        @Override public double completion() { return 1; } // follow() puts the robot at the path's end

        @Override public void stop() {
            stopCommands++;
            busy = false;
        }
    }
}
