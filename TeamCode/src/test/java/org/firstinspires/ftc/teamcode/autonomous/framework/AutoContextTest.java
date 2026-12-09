package org.firstinspires.ftc.teamcode.autonomous.framework;

import static org.junit.Assert.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import java.util.concurrent.atomic.AtomicBoolean;
import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.routines.ShootPreloadRoutine;
import org.junit.Test;
import org.mockito.ArgumentCaptor;

/**
 - Computer-run unit tests, not a Driver Station OpMode. Verify that PATH_TEST never
 - constructs a real mechanism action and COMPETITION reports missing Robot hardware.
 - These test mode behavior, not physical movement.
 */
public class AutoContextTest {
    private AutoContext context(AutoContext.Mode mode) {
        return new AutoContext(new AutoConfig("Test", Alliance.BLUE, StartSide.REAR, Pose.zero()),
                new Follower(null, null, null), null, mode);
    }

    @Test public void pathTestNeverConstructsOrRunsMechanismAction() {
        Action action = context(AutoContext.Mode.PATH_TEST).mechanismAction(robot -> {
            fail("Path testing must not access Robot or construct a real mechanism action");
            return null;
        });
        assertFalse(action.isFinished());
        action.start();
        assertTrue(action.isFinished());
        action.update();
        action.stop();
        assertTrue(action.isFinished());
    }

    @Test public void competitionReportsMissingRobotInsteadOfSkippingActions() {
        try {
            context(AutoContext.Mode.COMPETITION).mechanismAction(robot -> {
                fail("Factory should not run without Robot");
                return null;
            });
            fail("Missing Robot should be reported");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage().contains("requiresRobot"));
        }
    }

    @Test public void preloadRoutinePathTestCompletesWithoutMechanismsOrOdometryReadiness() {
        // Updated to use the new PreloadTipRoutine class
        AutoRoutine routine = new ShootPreloadRoutine(context(AutoContext.Mode.PATH_TEST));
        routine.start();
        routine.update();
        routine.stop();
        assertEquals(AutoRoutine.Result.SUCCEEDED, routine.result());
    }

    @Test public void parkOnlyAndPreloadRoutesWaitForAAndUseTheAllianceLoadingZone() {
        for (AutoCatalog.Entry entry : AutoCatalog.ENTRIES) {
            if (!entry.config.name.equals("Park Only") && !entry.config.name.equals("Preload + Park")) {
                continue;
            }
            Follower follower = mock(Follower.class);
            when(follower.pose()).thenReturn(entry.config.startPose);
            AtomicBoolean aDown = new AtomicBoolean(true);
            AutoRoutine routine = entry.create(new AutoContext(entry.config, follower, null,
                    AutoContext.Mode.PATH_TEST, aDown::get));

            routine.start();
            routine.update();
            verify(follower, never()).follow(any(Path.class));

            aDown.set(false);
            routine.update();
            aDown.set(true);
            routine.update();

            ArgumentCaptor<Path> park = ArgumentCaptor.forClass(Path.class);
            verify(follower).follow(park.capture());
            boolean red = entry.config.alliance == Alliance.RED;
            boolean approachFromAudienceWall = entry.config.startPose.y() < 72;
            Pose center = red ? FieldPoses.RED_PARK : FieldPoses.BLUE_PARK;
            Pose end = park.getValue().endPose();
            assertEquals(red ? 12.0 : 132.0, end.x(), 1e-6);
            assertEquals(center.y() + (approachFromAudienceWall ? -8.0 : 8.0), end.y(), 1e-6);
            assertEquals(0, Math.IEEEremainder(end.heading() - center.heading(), 2 * Math.PI), 1e-6);

            routine.update();
            assertEquals(AutoRoutine.Result.SUCCEEDED, routine.result());
        }
    }
}
