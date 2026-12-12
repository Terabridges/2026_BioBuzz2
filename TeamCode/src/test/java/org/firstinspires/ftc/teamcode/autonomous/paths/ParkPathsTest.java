package org.firstinspires.ftc.teamcode.autonomous.paths;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.ParkSpot;
import org.junit.Test;

/** Park routes clear the assumed partner and the Hive frame. */
public class ParkPathsTest {
    // Blue Two Tip Plus opposite-side shot spot, where both 2026-12-12 runs (09:33, 09:36) started the
    // park to Top and hit the Hive frame corner on the way
    private static final Pose BLUE_TWO_TIP_PLUS_SHOT = new Pose(94.7, 24.5, Math.toRadians(20.6));

    @Test public void blueTopFromTheOppositeSideShotClearsTheHiveFrame() {
        ParkPaths.Plan plan = ParkPaths.plan(BLUE_TWO_TIP_PLUS_SHOT, Alliance.BLUE, ParkSpot.TOP);
        assertTrue(plan.clear);
        assertTrue(plan.slides);
        assertEquals(ParkPaths.parkPose(Alliance.BLUE, ParkSpot.TOP).y(), plan.park.y(), 1e-9);
    }

    // Red Bottom is the same route rotated 180 degrees
    @Test public void redBottomFromTheOppositeSideShotClearsTheHiveFrame() {
        Pose redShot = FieldPoses.rotateForOppositeAlliance(BLUE_TWO_TIP_PLUS_SHOT);
        assertTrue(ParkPaths.plan(redShot, Alliance.RED, ParkSpot.BOTTOM).clear);
    }

    @Test public void routesThatAlreadyClearedKeepTheLevelEntryAndFullTurn() {
        ParkPaths.Plan plan = ParkPaths.plan(BLUE_TWO_TIP_PLUS_SHOT, Alliance.BLUE, ParkSpot.BOTTOM);
        assertTrue(plan.clear);
        assertEquals(1.0, plan.turnEnd, 1e-9);
    }
}
