package org.firstinspires.ftc.teamcode.autonomous.routines;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.argThat;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import java.util.concurrent.atomic.AtomicLong;
import org.firstinspires.ftc.teamcode.actions.Action;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;
import org.junit.Test;

public class PickupMovementTest {
    private final Follower follower = mock(Follower.class);
    private final Spinner spinner = mock(Spinner.class);
    private final Action collection = mock(Action.class);
    private final AtomicLong clock = new AtomicLong();
    private final Pose pickup = new Pose(10, 20, 0);
    private final PickupMovement movement;

    public PickupMovementTest() {
        Robot robot = mock(Robot.class);
        robot.intake = mock(Intake.class);
        robot.intake.spinner = spinner;
        AutoConfig config = new AutoConfig("Test", Alliance.RED, StartSide.AUDIENCE, pickup);
        movement = new PickupMovement(new AutoContext(config, follower, robot, AutoContext.Mode.COMPETITION),
                clock::get);
        when(follower.pose()).thenReturn(pickup);
    }

    @Test public void gardenStrafesLeftOnceWhenNotFullAndComesStraightBack() {
        Pose retreat = new Pose(10, 21, 0);
        when(spinner.getBallCount()).thenReturn(2);
        assertFalse(movement.canLeave(false, collection, PickupMovement.Location.GARDEN));
        verify(collection, never()).start();
        gardenAt(0);
        gardenAt(749);
        verify(follower, never()).hold(at(retreat));
        gardenAt(750);
        verify(follower).hold(at(retreat));

        gardenAt(800);
        verify(follower, never()).hold(pickup);
        when(follower.pose()).thenReturn(retreat);
        gardenAt(810);
        verify(follower).hold(pickup);
        when(follower.pose()).thenReturn(pickup);
        gardenAt(850);
        gardenAt(1099);
        assertFalse(movement.hasSettledAfterReturn());
        gardenAt(1100);
        gardenAt(1500);
        assertTrue(movement.hasSettledAfterReturn());
        verify(follower, times(1)).hold(at(retreat));
    }

    @Test public void gardenNeverStrafesOnceFull() {
        when(spinner.isFull()).thenReturn(true);
        gardenAt(0);
        gardenAt(750);
        gardenAt(2000);
        verify(follower, never()).hold(argThat(pose -> true));
    }

    @Test public void flowerWaitsForPickupProgressAndBoundsBothRetreatLegs() {
        Pose retreat = new Pose(9, 20, 0);
        flowerAt(0);
        when(spinner.getBallCount()).thenReturn(1);
        flowerAt(280);
        when(spinner.areAllBeamsBlocked()).thenReturn(true);
        flowerAt(580);
        verify(follower, never()).hold(at(retreat));
        when(spinner.areAllBeamsBlocked()).thenReturn(false);
        flowerAt(1329);
        verify(follower, never()).hold(at(retreat));
        flowerAt(1330);
        verify(follower).hold(at(retreat));

        when(follower.pose()).thenReturn(new Pose(9.5, 20, 0));
        flowerAt(1729);
        verify(follower, never()).hold(pickup);
        flowerAt(1730);
        verify(follower).hold(pickup);
        flowerAt(2130);
        flowerAt(2430);
        assertTrue(movement.hasSettledAfterReturn());
    }

    private void gardenAt(long milliseconds) {
        clock.set(milliseconds * 1_000_000L);
        assertFalse(movement.canLeave(true, collection, PickupMovement.Location.GARDEN));
    }

    private void flowerAt(long milliseconds) {
        clock.set(milliseconds * 1_000_000L);
        assertFalse(movement.canLeave(true, collection, PickupMovement.Location.FLOWER));
    }

    private static Pose at(Pose expected) {
        return argThat(actual -> actual != null && expected.distance(actual) < 1e-6
                && Math.abs(expected.heading() - actual.heading()) < 1e-6);
    }
}
