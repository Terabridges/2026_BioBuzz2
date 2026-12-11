package org.firstinspires.ftc.teamcode.autonomous.paths;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.ParkSpot;
import org.firstinspires.ftc.teamcode.config.RobotGeometry;
import org.firstinspires.ftc.teamcode.utility.driveUtility.PoseLogging;
import org.junit.Test;

/** Shared starting poses and the field transform used to switch alliances. */
public class FieldPosesTest {
    private static final double HALF_W = RobotGeometry.robotHalfWidth;   // 7.58 in.
    private static final double HALF_L = RobotGeometry.robotHalfLength;  // 8.19 in.
    private static final double WALL = RobotGeometry.wall;               // 1 in. gap from each wall

    private static void assertPose(Pose pose, double x, double y, double headingDeg) {
        assertEquals(x, pose.x(), 1e-9);
        assertEquals(y, pose.y(), 1e-9);
        // Pedro stores headings as 0–360, so -90 comes back as 270 (the same direction). Compare wrapped
        double diff = Math.toDegrees(pose.heading()) - headingDeg;
        assertEquals(0, ((diff % 360) + 540) % 360 - 180, 1e-9);
    }

    // Same as MainTeleOp's start pose, so a close reset puts the robot where TeleOp thinks it started
    @Test public void redCloseIsTheAudienceLeftCornerStartPlusTheWallGap() {
        Pose start = FieldPoses.AUDIENCE_LEFT_CORNER_START;
        assertPose(FieldPoses.allianceCorner(Alliance.RED, false),
                start.x() + WALL, start.y() + WALL, Math.toDegrees(start.heading()));
    }

    @Test public void redFarIsTheRearLeftCornerFacingTheAudience() {
        assertPose(FieldPoses.allianceCorner(Alliance.RED, true), HALF_W + WALL, 141.5 - HALF_L - WALL, -90);
    }

    @Test public void blueCornersAreOnTheRightWall() {
        assertPose(FieldPoses.allianceCorner(Alliance.BLUE, false), 141.5 - HALF_W - WALL, HALF_L + WALL, 90);
        assertPose(FieldPoses.allianceCorner(Alliance.BLUE, true), 141.5 - HALF_W - WALL, 141.5 - HALF_L - WALL, -90);
    }

    @Test public void oppositeAllianceRotatesPositionAndHeadingAboutFieldCenter() {
        Pose redPose = new Pose(30, 40, Math.toRadians(35));
        Pose bluePose = FieldPoses.rotateForOppositeAlliance(redPose);
        assertPose(bluePose, 111.5, 101.5, 215);
        assertPose(FieldPoses.rotateForOppositeAlliance(bluePose), 30, 40, 35);
    }

    // Every start pose is moved away from the end wall it's against, never into it
    @Test public void autonomousStartsMatchTheSelectedEndOfTheField() {
        assertPose(FieldPoses.RED_AUDIENCE_START, 22.75 + HALF_W, HALF_L + WALL, 270);
        assertPose(FieldPoses.RED_REAR_START, 70.75 - HALF_W, 141.5 - HALF_L - WALL, 90);
        assertPose(FieldPoses.BLUE_AUDIENCE_START, 70.75 + HALF_W, HALF_L + WALL, 270);
        assertPose(FieldPoses.BLUE_REAR_START, 118.75 - HALF_W, 141.5 - HALF_L - WALL, 90);
    }

    @Test public void loadingZonesAndFlowersUseTheInteriorTileSeams() {
        assertPose(FieldLandmarks.RED_LOADING_ZONE_CENTER, 5.5, 106.75, 0);
        assertPose(FieldLandmarks.BLUE_LOADING_ZONE_CENTER, 136, 34.75, 0);
        assertPose(FieldLandmarks.FLOWER_AUDIENCE_RIGHT_WALL_ANCHOR, 94.75, 0, 0);
        assertPose(FieldLandmarks.FLOWER_REAR_LEFT_WALL_ANCHOR, 46.75, 141.5, 0);
        assertPose(FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR, 0, 46.75, 0);
        assertPose(FieldLandmarks.FLOWER_BLUE_RIGHT_WALL_ANCHOR, 141.5, 94.75, 0);
    }

    @Test public void fieldCenterConvertsToTheFtcOrigin() {
        double[] ftc = PoseLogging.toPose2dFromPedroInchesAsFtcCenterRotatedWithoutHeading(
                new Pose(70.75, 70.75));
        assertEquals(0, ftc[0], 1e-9);
        assertEquals(0, ftc[1], 1e-9);
    }

    @Test public void allFlowerIntakePathsUseTheTestedSideWallDistance() {
        for (Alliance alliance : Alliance.values()) {
            boolean red = alliance == Alliance.RED;
            Pose farStart = red ? FieldPoses.RED_REAR_START : FieldPoses.BLUE_AUDIENCE_START;
            double endWallY = red ? 128.6157 : 12.8843;
            double sideWallX = red ? 12.8843 : 128.6157;
            TwoTipPaths twoTip = new TwoTipPaths(farStart, alliance);
            ThreeTipPaths threeTip = new ThreeTipPaths(farStart, alliance);
            Pose plusLineup = TwoTipPaths.sideFlowerLineup(alliance);

            assertEquals(endWallY, twoTip.rearFlowerApproach.endPose().y(), 1e-9);
            assertEquals(endWallY, twoTip.farPreloadToRearFlower.endPose().y(), 1e-9);
            assertEquals(endWallY, threeTip.farStartToRearFlower.endPose().y(), 1e-9);
            assertEquals(sideWallX, TwoTipPaths.sideFlowerApproach(plusLineup, alliance).endPose().x(), 1e-9);
            assertEquals(sideWallX, threeTip.closeGardenToSideFlower.endPose().x(), 1e-9);
            assertEquals(sideWallX, threeTip.farGardenToSideFlower.endPose().x(), 1e-9);
        }
    }

    @Test public void parkSpotsUseTheNewZoneCentersAndKeepFieldDirections() {
        double endOffset = 6.5 + HALF_L;
        assertPose(ParkPaths.parkPose(Alliance.RED, ParkSpot.MIDDLE), 12, 106.75, 90);
        assertPose(ParkPaths.parkPose(Alliance.BLUE, ParkSpot.MIDDLE), 129.5, 34.75, 270);
        assertPose(ParkPaths.parkPose(Alliance.RED, ParkSpot.BOTTOM), 12, 106.75 - endOffset, 90);
        assertPose(ParkPaths.parkPose(Alliance.BLUE, ParkSpot.TOP), 129.5, 34.75 + endOffset, 270);
    }
}
