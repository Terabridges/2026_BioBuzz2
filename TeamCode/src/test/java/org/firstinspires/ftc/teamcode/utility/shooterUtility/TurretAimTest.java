package org.firstinspires.ftc.teamcode.utility.shooterUtility;

import static org.junit.Assert.*;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.junit.After;
import org.junit.Test;

/**
 * The shooting zone: row 1 plus a third of row 2 behind the Cell being aimed at, tile columns 2–4 from
 * the alliance's side wall (x 22.75–94.75 for red, mirrored for blue).
 */
public class TurretAimTest {
    private static boolean inZone(Alliance alliance, double x, double y) {
        TurretAim aim = new TurretAim(alliance); // a new one each time, so the Cell comes from this y alone
        aim.update(x, y, 0);
        return aim.isInZone();
    }

    @Test public void redCloseZoneIsRowOneAndAThirdOfRowTwoInColumnsTwoToFour() {
        assertTrue(inZone(Alliance.RED, 30, 8));
        assertTrue(inZone(Alliance.RED, 90, 30));
        assertTrue(inZone(Alliance.RED, 22.75, 30.75));
        assertTrue(inZone(Alliance.RED, 94.75, 30.75));
        assertFalse(inZone(Alliance.RED, 94.8, 30));
        assertFalse(inZone(Alliance.RED, 12, 8));   // first column
        assertFalse(inZone(Alliance.RED, 100, 8));  // fifth column
        assertFalse(inZone(Alliance.RED, 60, 36));  // more than a third into row two
    }

    @Test public void farCellZoneIsTheSameThingFromTheFarWall() {
        assertTrue(inZone(Alliance.RED, 48, 120));
        assertTrue(inZone(Alliance.RED, 48, 110.75));
        assertFalse(inZone(Alliance.RED, 48, 110.7));
        assertFalse(inZone(Alliance.RED, 12, 120)); // first column
    }

    @Test public void blueZoneIsRedMirrored() {
        assertTrue(inZone(Alliance.BLUE, 111.5, 8)); // mirror of red x 30
        assertTrue(inZone(Alliance.BLUE, 51.5, 30)); // mirror of red x 90
        assertTrue(inZone(Alliance.BLUE, 46.75, 8));
        assertFalse(inZone(Alliance.BLUE, 46.7, 8));
        assertFalse(inZone(Alliance.BLUE, 132, 8)); // first column from blue's wall
    }

    @Test public void autonomousShootingSpotsAreInTheZone() {
        // Not required in auto (Outtake.setZoneRequired(false)), but nice to know they'd also pass in TeleOp
        Pose preload = FieldPoses.RED_AUDIENCE_START;
        Pose gardenShot = FieldPoses.TwoTip.REAR_FLOWER_LINEUP;
        assertTrue(inZone(Alliance.RED, preload.x(), preload.y()));
        assertTrue(inZone(Alliance.RED, gardenShot.x(), gardenShot.y()));
    }

    @Test public void blueAutonomousStartAimsAtTheRotatedRedHiveCell() {
        assertRotatedAim(FieldPoses.RED_REAR_START, FieldPoses.BLUE_AUDIENCE_START, TurretAim.Cell.CLOSE);
        assertRotatedAim(FieldPoses.RED_AUDIENCE_START, FieldPoses.BLUE_REAR_START, TurretAim.Cell.FAR);
    }

    @Test public void cameraTrackingKeepsTheSelectedCellAcrossTheFieldCenter() {
        TurretAim.targetShiftEnabled = true;
        TurretAim aim = new TurretAim(Alliance.BLUE);
        double farCellX = FieldLandmarks.FIELD_SIZE_INCHES - TurretAim.redFarCellX;
        Pose audience = new Pose(110, 25, Math.PI / 2);
        Pose rear = new Pose(105, 115, 3 * Math.PI / 2);

        aim.updateForFixedCell(audience, TurretAim.Cell.FAR);
        double audienceAngle = aim.getTurretAngle();
        assertEquals(TurretAim.Cell.FAR, aim.getCell());
        assertEquals(farCellX, aim.getAimX(), 1e-9);
        assertEquals(TurretAim.redFarCellY, aim.getAimY(), 1e-9);

        aim.updateForFixedCell(rear, TurretAim.Cell.FAR);
        assertEquals(TurretAim.Cell.FAR, aim.getCell());
        assertEquals(farCellX, aim.getAimX(), 1e-9);
        assertEquals(TurretAim.redFarCellY, aim.getAimY(), 1e-9);
        assertNotEquals(audienceAngle, aim.getTurretAngle(), 1e-9);

        aim.updateForFixedCell(rear, TurretAim.Cell.CLOSE);
        assertEquals(TurretAim.Cell.CLOSE, aim.getCell());
        assertEquals(TurretAim.redCloseCellY, aim.getAimY(), 1e-9);
    }

    private static void assertRotatedAim(Pose redStart, Pose blueStart, TurretAim.Cell blueCell) {
        TurretAim red = new TurretAim(Alliance.RED);
        red.update(redStart);
        TurretAim blue = new TurretAim(Alliance.BLUE);
        blue.update(blueStart);

        assertEquals(blueCell, blue.getCell());
        assertEquals(141.5 - red.getTargetX(), blue.getTargetX(), 1e-6);
        assertEquals(141.5 - red.getTargetY(), blue.getTargetY(), 1e-6);
        assertEquals(0, TurretAim.wrapAngle(blue.getTurretAngle() - red.getTurretAngle()), 1e-6);
    }

    //---------------- Shooting on the move ----------------
    // Lead settings are static (Panels), so put them back after every test
    @After public void resetLeadSettings() {
        TurretAim.leadEnabled = true;
        TurretAim.leadScale = 1.0;
        TurretAim.leadMinSpeed = 2;
        TurretAim.leadIterations = 5;
        TurretAim.targetShiftEnabled = false;
    }

    // Robot straight back from the red close Cell, facing it (heading 90 deg = +y)
    private static final double X = TurretAim.redCloseCellX, Y = 20, HEADING = Math.PI / 2;

    @Test public void stoppedRobotAimsStraightAtTheCell() {
        TurretAim still = new TurretAim(Alliance.RED);
        still.update(X, Y, HEADING);
        TurretAim zeroVelocity = new TurretAim(Alliance.RED);
        zeroVelocity.update(X, Y, HEADING, 0, 0);

        assertFalse(zeroVelocity.isLeading());
        assertEquals(still.getTurretAngle(), zeroVelocity.getTurretAngle(), 1e-9);
        assertEquals(zeroVelocity.getRealDistance(), zeroVelocity.getDistance(), 1e-9);
    }

    @Test public void slowerThanLeadMinSpeedCountsAsStopped() {
        TurretAim aim = new TurretAim(Alliance.RED);
        aim.update(X, Y, HEADING, 1, 1); // about 1.4 in/s
        assertFalse(aim.isLeading());
        assertEquals(0, aim.getLeadOffset(), 1e-9);
    }

    @Test public void drivingRightAimsLeftOfTheCellByVelocityTimesFlightTime() {
        TurretAim aim = new TurretAim(Alliance.RED);
        aim.update(X, Y, HEADING, 40, 0); // strafing right (+x) at 40 in/s

        assertTrue(aim.isLeading());
        assertTrue("aim point is left of the Cell", aim.getAimX() < aim.getTargetX());
        assertEquals(aim.getTargetY(), aim.getAimY(), 1e-9);
        assertTrue("turret turns left (counterclockwise)", aim.getTurretAngle() > 0);
        // Settled: the lead matches the table's flight time for the distance it ends up using
        double t = new ShooterData().getShotTimeVal(aim.getDistance());
        assertEquals(40 * t, aim.getTargetX() - aim.getAimX(), 0.05);
        assertEquals(t, aim.getFlightTime(), 0.01);
    }

    @Test public void drivingTowardTheCellShortensTheTableDistance() {
        TurretAim aim = new TurretAim(Alliance.RED);
        aim.update(X, Y, HEADING, 0, 30); // driving toward the Cell
        assertTrue(aim.getDistance() < aim.getRealDistance());
        assertEquals(0, aim.getTurretAngle(), 1e-6); // still straight ahead
    }

    @Test public void leadScaleMultipliesTheFlightTime() {
        TurretAim normal = new TurretAim(Alliance.RED);
        normal.update(X, Y, HEADING, 40, 0);
        TurretAim.leadScale = 0.5;
        TurretAim half = new TurretAim(Alliance.RED);
        half.update(X, Y, HEADING, 40, 0);
        assertTrue(half.getLeadOffset() < normal.getLeadOffset());
    }

    @Test public void leadCanBeTurnedOff() {
        TurretAim.leadEnabled = false;
        TurretAim aim = new TurretAim(Alliance.RED);
        aim.update(X, Y, HEADING, 40, 0);
        assertFalse(aim.isLeading());
        assertEquals(aim.getRealDistance(), aim.getDistance(), 1e-9);
    }

    @Test public void shotTimeTableMatchesTheMeasuredRows() {
        ShooterData data = new ShooterData();
        // Smoothed table (2026-11-29), rows at 18 / 44.6 / 80 in.
        assertEquals(0.50, data.getShotTimeVal(18), 1e-9);
        assertEquals(0.68, data.getShotTimeVal(44.6), 1e-9);
        assertEquals(0.85, data.getShotTimeVal(80), 1e-9);
        assertEquals(0.85, data.getShotTimeVal(200), 1e-6); // held flat past the last row
        assertEquals(data.INVALID, data.getShotTimeVal(0), 1e-9);
    }

    //---------------- Dynamic Aperture / Target X Shifting ----------------

    @Test public void targetShiftIsOffByDefault() {
        TurretAim aiming = new TurretAim(Alliance.RED);
        aiming.update(12, TurretAim.redCloseCellY - 30, Math.PI / 2.0); // well off to the side
        assertEquals(TurretAim.redCloseCellX, aiming.getTargetX(), 1e-9);
    }

    @Test public void targetXShiftsToMaximizeCrossSection() {
        TurretAim.targetShiftEnabled = true;
        TurretAim aiming = new TurretAim(Alliance.RED);
        double heading = Math.PI / 2.0;

        // 1. Center Test
        aiming.update(TurretAim.redCloseCellX, TurretAim.redCloseCellY - 30, heading);
        double centerTargetX = aiming.getTargetX();

        // 2. Left Side Test
        aiming.update(12, TurretAim.redCloseCellY - 30, heading);
        double leftTargetX = aiming.getTargetX();

        // 3. Right Side Test
        aiming.update(100, TurretAim.redCloseCellY - 30, heading);
        double rightTargetX = aiming.getTargetX();

        assertTrue("Target plane intersection should shift right when robot is left", leftTargetX > centerTargetX);
        assertTrue("Target plane intersection should shift left when robot is right", rightTargetX < centerTargetX);
    }

    @Test public void printTargetXGrid() {
        TurretAim.targetShiftEnabled = true;
        TurretAim aiming = new TurretAim(Alliance.RED);
        double heading = Math.PI / 2.0;

        System.out.println("\n=== TargetX Grid (Red Alliance) ===");
        System.out.printf("%-10s", "Y \\ X");

        double[] grid = {0, FieldLandmarks.tileSeam(1), FieldLandmarks.tileSeam(2), FieldLandmarks.tileSeam(3),
                FieldLandmarks.tileSeam(4), FieldLandmarks.tileSeam(5), FieldLandmarks.FIELD_SIZE_INCHES};
        for (double x : grid) {
            System.out.printf("%-10.2f", x);
        }
        System.out.println();

        for (double y : grid) {
            System.out.printf("%-10.2f", y);

            for (double x : grid) {
                aiming.update(x, y, heading);
                System.out.printf("%-10.2f", aiming.getTargetX());
            }
            System.out.println();
        }
    }

    @Test
    public void distanceScaledSensitivityShiftsMoreWhenClose() {
        TurretAim.targetShiftEnabled = true;
        TurretAim aiming = new TurretAim(Alliance.RED);
        double heading = Math.PI / 2.0;

        double robotX = TurretAim.redCloseCellX - 11.25;

        // 1. Test at 24 inches depth
        aiming.update(robotX, TurretAim.redCloseCellY - 24, heading);
        double closeTargetX = aiming.getTargetX();

        // 2. Test at 96 inches depth
        aiming.update(robotX, TurretAim.redCloseCellY - 96, heading);
        double farTargetX = aiming.getTargetX();

        System.out.println("Base Target: " + TurretAim.redCloseCellX);
        System.out.println("TargetX at 24 inches deep: " + closeTargetX);
        System.out.println("TargetX at 96 inches deep: " + farTargetX);

        // --- The Logic Check ---
        // Prove that the shift is more aggressive when the robot is closer to the hive.
        // We avoid hardcoded expected values here because the exact math depends on
        // the physical turretOffsetForward and turretOffsetLeft defined in TurretAim.
        assertTrue("Target should shift more aggressively when close to the hive",
                closeTargetX > farTargetX);

        // Ensure it shifts in the correct direction (robot on left, target shifts right)
        assertTrue("Target should shift to the right when robot is on the left",
                closeTargetX > TurretAim.redCloseCellX);
    }
}
