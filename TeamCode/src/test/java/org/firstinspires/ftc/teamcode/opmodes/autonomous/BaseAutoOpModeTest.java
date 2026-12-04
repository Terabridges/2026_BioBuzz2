package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static org.junit.Assert.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Lights;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.junit.After;
import org.junit.Test;

/** Computer tests for lifecycle ownership and cleanup, without initializing robot hardware. */
public class BaseAutoOpModeTest {
    @After public void clearHandoff() { FollowerManager.clearHandoff(); }
    private static final class TestFollower extends Follower {
        int updates;
        int stops;
        Pose pose = Pose.zero();

        TestFollower() { super(null, null, null); }
        @Override public void update() { updates++; }
        @Override public void stop() { stops++; }
        @Override public void setPose(Pose pose) { this.pose = pose; }
        @Override public Pose pose() { return pose; }
    }

    private static final class TestRoutine implements AutoRoutine {
        Result result = Result.READY;
        int updates;
        int stops;
        boolean finishOnUpdate;
        boolean parks;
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

        TestAuto() {
            telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                    new Class<?>[]{Telemetry.class}, (proxy, method, args) -> {
                        if (method.getReturnType() == boolean.class) return false;
                        return null;
                    });
        }
        @Override protected AutoContext.Mode executionMode() { return mode; }
        // Even if a subclass requests Robot, PATH_TEST must never construct it.
        @Override protected boolean usesRobot() { return requestRobot; }
        @Override protected Robot createRobot() {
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
        FollowerManager teleop = FollowerManager.forTeleOp(null);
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
        assertSame(auto.follower, FollowerManager.forTeleOp(null).follower());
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
