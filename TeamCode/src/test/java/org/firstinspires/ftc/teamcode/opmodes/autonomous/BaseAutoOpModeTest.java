package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static org.junit.Assert.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.lang.reflect.Proxy;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.ParkSpot;
import org.firstinspires.ftc.teamcode.autonomous.paths.ParkPaths;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Lights;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.junit.After;
import org.junit.Test;

/** Computer tests for lifecycle ownership and cleanup, without initializing robot hardware. */
public class BaseAutoOpModeTest {
    @After public void clearHandoff() { FollowerManager.clearHandoff(); }
    private static final class TestFollower extends Follower {
        int updates;
        int stops;
        int pathsStarted;
        boolean busy;
        Path parkPath;
        Pose pose = Pose.zero();

        TestFollower() { super(null, null, null); }
        @Override public void update() { updates++; }
        @Override public void stop() { stops++; }
        @Override public void setPose(Pose pose) { this.pose = pose; }
        @Override public Pose pose() { return pose; }
        @Override public boolean isBusy() { return busy; }
        @Override public void follow(Path path) {
            pathsStarted++;
            parkPath = path;
            busy = true;
        }
    }

    private static final class TestRoutine implements AutoRoutine {
        Result result = Result.READY;
        int updates;
        int stops;
        boolean finishOnUpdate;
        boolean parks;
        boolean alreadyParking;
        RuntimeException startFailure;
        RuntimeException updateFailure;
        RuntimeException stopFailure;

        @Override public void start() {
            result = Result.RUNNING;
            if (startFailure != null) throw startFailure;
        }
        @Override public void update() {
            updates++;
            if (updateFailure != null) throw updateFailure;
            if (finishOnUpdate) result = Result.SUCCEEDED;
        }
        @Override public void stop() {
            stops++;
            if (!isFinished()) result = Result.CANCELLED;
            if (stopFailure != null) throw stopFailure;
        }
        @Override public Result result() { return result; }
        @Override public boolean isParking() { return alreadyParking; }
        @Override public boolean hasParked() { return parks && result == Result.SUCCEEDED; }
        @Override public String state() { return result.name(); }
    }

    private static final class TestAuto extends BaseAutoOpMode {
        final AutoConfig config = new AutoConfig("Test", Alliance.BLUE, StartSide.REAR, Pose.zero());
        TestFollower follower;
        TestRoutine nextRoutine = new TestRoutine();
        AutoContext createdContext;
        AutoContext.Mode mode = AutoContext.Mode.PATH_TEST;
        boolean requestRobot = true;
        Robot testRobot;

        TestAuto() {
            hardwareMap = new HardwareMap(null, null);
            telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                    new Class<?>[]{Telemetry.class}, (proxy, method, args) -> {
                        if (method.getReturnType() == boolean.class) return false;
                        return null;
                    });
        }
        @Override protected AutoContext.Mode executionMode() { return mode; }
        // Even if a subclass requests Robot, PATH_TEST must never construct it.
        @Override protected boolean usesRobot() { return requestRobot; }
        @Override protected boolean usesParkDeadline() { return mode == AutoContext.Mode.COMPETITION; }
        @Override protected Robot createRobot() {
            if (testRobot != null) return testRobot;
            throw new AssertionError("Path tests must not construct Robot");
        }
        @Override protected Follower createFollower() {
            follower = new TestFollower();
            return follower;
        }
        @Override protected AutoConfig selectedConfig() { return config; }
        @Override protected AutoRoutine createRoutine(AutoContext context) {
            createdContext = context;
            return nextRoutine;
        }
    }

    @Test public void initDoesNotStartRoutineAndLoopUpdatesFollowerExactlyOnce() {
        TestAuto auto = new TestAuto();
        auto.init();
        auto.init_loop();
        assertNull(auto.createdContext);
        assertEquals(AutoRoutine.Result.READY, auto.nextRoutine.result());
        auto.start();
        assertEquals(AutoContext.Mode.PATH_TEST, auto.createdContext.mode);
        int before = auto.follower.updates;
        auto.loop();
        assertEquals(before + 1, auto.follower.updates);
        assertEquals(1, auto.nextRoutine.updates);
    }

    @Test public void competitionInitLeavesMechanismsAndDriveIdle() {
        TestAuto auto = new TestAuto();
        auto.mode = AutoContext.Mode.COMPETITION;
        auto.init();
        auto.init_loop();
        assertEquals(0, auto.follower.updates);
        assertNull(auto.createdContext);
        auto.stop();
    }

    @Test public void completionCleansUpOnceAndStopsFurtherUpdates() {
        TestAuto auto = new TestAuto();
        auto.nextRoutine.finishOnUpdate = true;
        auto.init();
        auto.start();
        auto.loop();
        assertEquals(AutoRoutine.Result.SUCCEEDED, auto.nextRoutine.result());
        assertEquals(1, auto.nextRoutine.stops);
        int followerStops = auto.follower.stops;
        int followerUpdates = auto.follower.updates;
        auto.stop();
        auto.loop();
        assertEquals(1, auto.nextRoutine.stops);
        assertEquals(followerStops, auto.follower.stops);
        assertEquals(followerUpdates, auto.follower.updates);
    }

    @Test public void updateFailureStillStopsFollowerIfRoutineCleanupAlsoFails() {
        TestAuto auto = new TestAuto();
        RuntimeException original = new IllegalStateException("Update failed");
        RuntimeException cleanup = new IllegalStateException("Cleanup failed");
        auto.nextRoutine.updateFailure = original;
        auto.nextRoutine.stopFailure = cleanup;
        auto.init();
        auto.start();
        int before = auto.follower.stops;
        try {
            auto.loop();
            fail("Routine failure must be reported");
        } catch (RuntimeException failure) {
            assertSame(original, failure);
            assertArrayEquals(new Throwable[]{cleanup}, failure.getSuppressed());
        }
        assertEquals(before + 1, auto.follower.stops);
        assertEquals(1, auto.nextRoutine.stops);
    }

    @Test public void startFailureCleansUpBeforeReportingFailure() {
        TestAuto auto = new TestAuto();
        RuntimeException original = new IllegalStateException("Start failed");
        auto.nextRoutine.startFailure = original;
        auto.init();
        int before = auto.follower.stops;
        try {
            auto.start();
            fail("Routine failure must be reported");
        } catch (RuntimeException failure) {
            assertSame(original, failure);
        }
        assertEquals(before + 1, auto.follower.stops);
        assertEquals(1, auto.nextRoutine.stops);
    }

    @Test public void reinitializationStopsOldRunAndStartsWithFreshRoutineState() {
        TestAuto auto = new TestAuto();
        auto.init();
        auto.start();
        TestRoutine oldRoutine = auto.nextRoutine;
        TestFollower oldFollower = auto.follower;
        auto.nextRoutine = new TestRoutine();
        auto.init();
        assertEquals(1, oldRoutine.stops);
        assertEquals(AutoRoutine.Result.CANCELLED, oldRoutine.result());
        assertNotSame(oldFollower, auto.follower);
        auto.init_loop();
        assertEquals(0, auto.nextRoutine.updates);
        auto.start();
        auto.loop();
        assertEquals(1, auto.nextRoutine.updates);
    }

    @Test public void completedCompetitionAutoHandsItsActualFollowerToTeleop() {
        TestAuto auto = new TestAuto();
        auto.mode = AutoContext.Mode.COMPETITION;
        auto.requestRobot = false;
        auto.nextRoutine.finishOnUpdate = true;
        auto.init();
        auto.start();
        auto.loop();
        FollowerManager teleop = FollowerManager.forTeleOp(auto.hardwareMap);
        assertTrue(teleop.resumedFromAuto());
        assertEquals(Alliance.BLUE, teleop.allianceFromAuto().orElse(null));
        assertSame(auto.follower, teleop.follower());
        int updates = auto.follower.updates;
        auto.loop();
        assertEquals(updates, auto.follower.updates);
    }

    @Test public void driverStationStopAfterStartAlsoOffersTheFollower() {
        TestAuto auto = new TestAuto();
        auto.mode = AutoContext.Mode.COMPETITION;
        auto.requestRobot = false;
        auto.init();
        auto.start();
        auto.stop();
        assertEquals(AutoRoutine.Result.CANCELLED, auto.nextRoutine.result());
        assertSame(auto.follower, FollowerManager.forTeleOp(auto.hardwareMap).follower());
    }

    @Test public void deadlineStopsTheCurrentActionAndMechanismsAndParksFromTheActualPose() throws Exception {
        TestAuto auto = new TestAuto();
        auto.mode = AutoContext.Mode.COMPETITION;
        Robot robot = mock(Robot.class);
        robot.outtake = mock(Outtake.class);
        robot.intake = mock(Intake.class);
        robot.intake.spinner = mock(Spinner.class);
        robot.vision = mock(Vision.class);
        auto.testRobot = robot;
        auto.init();
        auto.start();
        Pose current = new Pose(120, 38, 0);
        auto.follower.pose = current;

        setAutoTime(auto, 27.4);
        auto.loop();
        assertEquals(0, auto.nextRoutine.stops);
        assertEquals(1, auto.nextRoutine.updates);

        setAutoTime(auto, 27.5);
        auto.loop();
        assertEquals(1, auto.nextRoutine.stops);
        assertEquals(1, auto.nextRoutine.updates);
        assertEquals(1, auto.follower.pathsStarted);
        assertEquals(0, auto.follower.parkPath.get(0).distance(current), 1e-6);
        assertEquals(0, auto.follower.parkPath.endPose().distance(ParkPaths.parkPose(Alliance.BLUE, ParkSpot.TOP)), 1e-6); // Blue default
        verify(robot).stop();

        auto.loop();
        auto.follower.busy = false;
        auto.loop();
        auto.stop();
        assertEquals(1, auto.follower.pathsStarted);
        assertEquals(1, auto.nextRoutine.stops);
        verify(robot, times(1)).update();
        verify(robot, times(1)).stop();
        assertSame(auto.follower, FollowerManager.forTeleOp(auto.hardwareMap).follower());
    }

    @Test public void deadlineDoesNotRestartAnActiveParkOrInterruptPathTest() throws Exception {
        for (AutoContext.Mode mode : AutoContext.Mode.values()) {
            TestAuto auto = new TestAuto();
            auto.mode = mode;
            auto.requestRobot = false;
            auto.nextRoutine.alreadyParking = mode == AutoContext.Mode.COMPETITION;
            auto.init();
            auto.start();
            setAutoTime(auto, 27.5);
            auto.loop();
            assertEquals(1, auto.nextRoutine.updates);
            assertEquals(0, auto.nextRoutine.stops);
            assertEquals(0, auto.follower.pathsStarted);
            auto.stop();
        }
    }

    private static void setAutoTime(TestAuto auto, double seconds) throws Exception {
        Field timerField = BaseAutoOpMode.class.getDeclaredField("autoTimer");
        timerField.setAccessible(true);
        for (Field field : ElapsedTime.class.getDeclaredFields()) {
            if (field.getType() == long.class && !Modifier.isStatic(field.getModifiers())) {
                field.setAccessible(true);
                field.setLong(timerField.get(auto), System.nanoTime() - (long) (seconds * 1_000_000_000L));
                return;
            }
        }
        throw new AssertionError("ElapsedTime start timestamp not found");
    }

    @Test public void parkedAutoFlashesLightsUntilStoppedWithoutUpdatingTheFollower() throws Exception {
        Servo left = mock(Servo.class);
        Servo right = mock(Servo.class);
        TestAuto auto = new TestAuto();
        auto.hardwareMap = new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) {
                return type.cast(name.equals("light_left") ? left : right);
            }
        };
        auto.mode = AutoContext.Mode.COMPETITION;
        auto.requestRobot = false;
        auto.nextRoutine.parks = true;
        auto.init();
        auto.start();
        auto.loop();
        verifyNoInteractions(left, right);

        auto.nextRoutine.finishOnUpdate = true;
        auto.loop();
        verify(left).setPosition(Lights.GREEN);
        verify(right).setPosition(Lights.GREEN);
        int followerUpdates = auto.follower.updates;
        int routineUpdates = auto.nextRoutine.updates;

        Field start = BaseAutoOpMode.class.getDeclaredField("parkLightStartNs");
        start.setAccessible(true);
        start.setLong(auto, System.nanoTime() - 550_000_000L);
        auto.loop();
        verify(left).setPosition(Lights.RED);
        verify(right).setPosition(Lights.RED);
        assertEquals(followerUpdates, auto.follower.updates);
        assertEquals(routineUpdates, auto.nextRoutine.updates);

        auto.stop();
        verify(left).setPosition(Lights.OFF);
        verify(right).setPosition(Lights.OFF);
        assertEquals(1, auto.nextRoutine.stops);
    }
}
