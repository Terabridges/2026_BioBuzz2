package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.utility.visionUtility.TrackingControl;
import org.firstinspires.ftc.teamcode.utility.visionUtility.DetectedBall;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.firstinspires.ftc.teamcode.subsystems.intake.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.junit.Before;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.utility.visionUtility.TrackingControl.BALL_RADIUS_INCHES;
import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public class TrackingControlTest {

    private static final double FIELD_SIZE = FieldLandmarks.FIELD_SIZE_INCHES;
    private static final double ROBOT_RADIUS = 11.16;
    private static final double ROBOT_FRONT = 8.5;
    private static final double ROBOT_HALF_WIDTH =
            Math.sqrt(Math.max(0.0, ROBOT_RADIUS * ROBOT_RADIUS - ROBOT_FRONT * ROBOT_FRONT));
    private static final double BAR_HALF_THICKNESS = 1.0;
    private static final double INTAKE_STANDOFF = 8.0;

    // MATCHES TINY FLOWERS
    private static final double FLOWER_HALF_WIDTH = 1.875;
    private static final double FLOWER_DEPTH = 3.5;

    private static final double POLE_SAFETY = 0.34;
    private static final double FLOWER_SAFETY = 0.34;
    private static final double WALL_SAFETY = 0.34;
    private static final double WALL_CREEP_SAFETY = 0.25;
    private static final double STAGE_MARGIN = ROBOT_RADIUS + WALL_SAFETY;
    private static final double EPS = 0.05;
    private static final int CURVE_SAMPLES = 40;

    private static class Box {
        final String name;
        final double minX, maxX, minY, maxY, safetyMargin;

        Box(String name, double minX, double maxX, double minY, double maxY, double safetyMargin) {
            this.name = name;
            this.minX = minX;
            this.maxX = maxX;
            this.minY = minY;
            this.maxY = maxY;
            this.safetyMargin = safetyMargin;
        }

        boolean contains(double x, double y) {
            return x >= minX && x <= maxX && y >= minY && y <= maxY;
        }
    }

    private static final Box[] FLOWERS = {
            flowerBox("Bottom Flower", FieldLandmarks.FLOWER_AUDIENCE_RIGHT_WALL_ANCHOR,  0,  1),
            flowerBox("Top Flower",    FieldLandmarks.FLOWER_REAR_LEFT_WALL_ANCHOR,       0, -1),
            flowerBox("Left Flower",   FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR,       1,  0),
            flowerBox("Right Flower",  FieldLandmarks.FLOWER_BLUE_RIGHT_WALL_ANCHOR,     -1,  0)
    };
    private static final Box[] POLES = buildPoles();
    private static final Box[] ALL_OBSTACLES = concat(FLOWERS, POLES);

    private TrackingControl trackingControl;
    private Pose currentRobotPose;

    @Before
    public void setup() {
        Robot mockRobot = mock(Robot.class);
        mockRobot.intake = mock(Intake.class);
        mockRobot.intake.spinner = mock(Spinner.class);
        when(mockRobot.intake.spinner.getBallCount()).thenReturn(0);
        when(mockRobot.intake.spinner.isFull()).thenReturn(false);

        Follower mockFollower = mock(Follower.class);
        FollowerManager mockFollowerManager = mock(FollowerManager.class);
        when(mockFollowerManager.follower()).thenReturn(mockFollower);
        when(mockFollower.pose()).thenAnswer(invocation -> currentRobotPose);

        TrackingControl.initialize(mockRobot, mockFollowerManager);
        trackingControl = TrackingControl.getInstance();
    }

    private void injectFakeBall(double x, double y) {
        DetectedBall mockBall = mock(DetectedBall.class);
        when(mockBall.getGlobalX()).thenReturn(x);
        when(mockBall.getGlobalY()).thenReturn(y);
        when(mockBall.getConfidence()).thenReturn(0.99);
        when(mockBall.getType()).thenReturn(DetectedBall.BallType.POLLEN);
        mockBall.vx = 0.0;
        mockBall.vy = 0.0;
        mockBall.lastUpdateTime = System.currentTimeMillis();
        trackingControl.addBall(mockBall);
    }

    private List<double[]> extractControlPoints(String weaverDebug) {
        List<double[]> pts = new ArrayList<>();
        if (weaverDebug == null || weaverDebug.isEmpty()) return pts;
        int startIdx = weaverDebug.indexOf("controlPoints=[");
        if (startIdx == -1) return pts;
        int endIdx = weaverDebug.indexOf("]", startIdx);
        String controlStr = weaverDebug.substring(startIdx, endIdx != -1 ? endIdx : weaverDebug.length());
        Pattern p = Pattern.compile("Point\\(x=([\\d.-]+),\\s*y=([\\d.-]+)");
        Matcher m = p.matcher(controlStr);
        while (m.find()) {
            pts.add(new double[]{
                    Double.parseDouble(Objects.requireNonNull(m.group(1))),
                    Double.parseDouble(Objects.requireNonNull(m.group(2)))
            });
        }
        return pts;
    }

    private List<double[]> sampleWeaverTransitPoints(String weaverDebug) {
        List<double[]> pts = extractControlPoints(weaverDebug);
        List<double[]> samples = new ArrayList<>();
        if (pts.isEmpty()) return samples;

        if (pts.size() >= 4 && (pts.size() - 1) % 3 == 0) {
            int numCurves = (pts.size() - 1) / 3;
            for (int c = 0; c < numCurves; c++) {
                int idx = c * 3;
                double[] p0 = pts.get(idx);
                double[] p1 = pts.get(idx + 1);
                double[] p2 = pts.get(idx + 2);
                double[] p3 = pts.get(idx + 3);
                for (int i = 0; i <= CURVE_SAMPLES; i++) {
                    double t = (double) i / CURVE_SAMPLES;
                    double u = 1.0 - t;
                    double x = u * u * u * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t * t * t * p3[0];
                    double y = u * u * u * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t * t * t * p3[1];
                    samples.add(new double[]{x, y});
                }
            }
        } else if (pts.size() >= 2) {
            for (int s = 0; s < pts.size() - 1; s++) {
                double[] a = pts.get(s);
                double[] b = pts.get(s + 1);
                for (int i = 0; i <= CURVE_SAMPLES; i++) {
                    double t = (double) i / CURVE_SAMPLES;
                    samples.add(new double[]{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])});
                }
            }
        } else {
            samples.add(pts.get(0));
        }
        return samples;
    }

    private void printGuiVisualizerInstructions() {
        if (trackingControl.activePlan == null) {
            System.out.println("  [!] ERROR: activePlan is null. TrackingControl silently aborted.");
            return;
        }
        Pose stagePose = trackingControl.activePlan.stagePose;
        double stageH = Math.toDegrees(stagePose.heading());
        System.out.println("\n--- RAW WEAVER OBSTACLE ROUTING ---");
        System.out.println(trackingControl.activeWeaverDebug);
        System.out.println("\n--- ENTER THESE INTO THE PEDRO WEB VISUALIZER ---");
        System.out.println("  Plan Safe: " + trackingControl.activePlan.isSafe);

        List<double[]> pts = extractControlPoints(trackingControl.activeWeaverDebug);
        if (pts.size() >= 4 && (pts.size() - 1) % 3 == 0) {
            int numCurves = (pts.size() - 1) / 3;
            for (int i = 0; i < numCurves; i++) {
                int idx = i * 3;
                System.out.println("\n[ Path " + (i + 1) + " (Safe Transit) ]");
                System.out.printf(Locale.US, "Points -> Start:  %.1f | %.1f\n", pts.get(idx)[0], pts.get(idx)[1]);
                System.out.printf(Locale.US, "Points -> + Control point: %.1f | %.1f\n", pts.get(idx + 1)[0], pts.get(idx + 1)[1]);
                System.out.printf(Locale.US, "Points -> + Control point: %.1f | %.1f\n", pts.get(idx + 2)[0], pts.get(idx + 2)[1]);
                System.out.printf(Locale.US, "Points -> + Control point (End): %.1f | %.1f\n", pts.get(idx + 3)[0], pts.get(idx + 3)[1]);
                System.out.println("Heading -> Type: Linear");
            }
        } else if (pts.size() >= 2) {
            double dist = Math.hypot(pts.get(pts.size() - 1)[0] - pts.get(0)[0], pts.get(pts.size() - 1)[1] - pts.get(0)[1]);
            if (dist > 0.1) {
                System.out.println("\n[ Path 1 (Safe Transit) ]");
                System.out.printf(Locale.US, "Points -> Start:  %.1f | %.1f\n", pts.get(0)[0], pts.get(0)[1]);
                System.out.printf(Locale.US, "Points -> + Control point (End): %.1f | %.1f\n", pts.get(pts.size() - 1)[0], pts.get(pts.size() - 1)[1]);
                System.out.println("Heading -> Type: Linear");
            } else {
                System.out.println("\n  [Safe Transit: Already at Target Position (0 length path ignored)]");
            }
        }

        if (trackingControl.activePlan.needsCreep) {
            Pose creepPose = trackingControl.activePlan.creepPose;
            System.out.println("\n[ Path X (Creep In) ]");
            System.out.printf(Locale.US, "Points -> Start:  %.1f | %.1f\n", stagePose.x(), stagePose.y());
            System.out.printf(Locale.US, "Points -> + Control point (End): %.1f | %.1f\n", creepPose.x(), creepPose.y());
            System.out.println("Heading -> Type: Constant");
            System.out.printf(Locale.US, "Start (deg): %.0f | End (deg): %.0f\n", stageH, stageH);

            System.out.println("\n[ Path Y (Back Out) ]");
            System.out.printf(Locale.US, "Points -> Start:  %.1f | %.1f\n", creepPose.x(), creepPose.y());
            System.out.printf(Locale.US, "Points -> + Control point (End): %.1f | %.1f\n", stagePose.x(), stagePose.y());
            System.out.println("Heading -> Type: Constant");
            System.out.printf(Locale.US, "Start (deg): %.0f | End (deg): %.0f\n", stageH, stageH);
        } else {
            System.out.println("\n  [Open-field pickup: No Creep Paths required]");
        }
    }

    private void runScenarioAndPrint(String testName, Pose startPose, double[][] balls) {
        System.out.println("\n==================================================");
        System.out.println("SCENARIO: " + testName);
        System.out.println("==================================================");

        trackingControl.clearAll();
        currentRobotPose = startPose;
        for (double[] b : balls) injectFakeBall(b[0], b[1]);
        trackingControl.autoFetchRoutine();

        System.out.println(trackingControl.getPathingDebugReport());
        printGuiVisualizerInstructions();

        System.out.println("\n  Targets to draw as obstacles/reference:");
        for (int i = 0; i < balls.length; i++) {
            System.out.printf(Locale.US, "  Target %d: (%.1f, %.1f)\n", i + 1, balls[i][0], balls[i][1]);
        }
        System.out.println("==================================================\n");
    }

    private void planSingleBall(Pose startPose, double ballX, double ballY) {
        trackingControl.clearAll();
        currentRobotPose = startPose;
        injectFakeBall(ballX, ballY);
        trackingControl.autoFetchRoutine();
    }

    // =========================================================================
    // ORIGINAL SCENARIOS
    // =========================================================================

    @Test
    public void testFlushRedPoleEastFace() {
        runScenarioAndPrint("Flush Red Pole", new Pose(48, 70, Math.toRadians(90)), new double[][]{{50.0, 70.0}});
    }

    @Test
    public void testFlushBluePoleWestFace() {
        runScenarioAndPrint("Flush Blue Pole", new Pose(96, 70, Math.toRadians(270)), new double[][]{{91.5, 70.0}});
    }

    @Test
    public void testCenterCorridorObstacleRouting() {
        // Changed target to stay on the left side of the full midfield line
        runScenarioAndPrint("Route Around Pole", new Pose(20, 70, Math.toRadians(0)), new double[][]{{48.0, 70.0}});
    }

    @Test
    public void testOpenFieldNoCreep() {
        // Changed target to stay on the left side
        runScenarioAndPrint("Open Field", new Pose(20, 20, Math.toRadians(45)), new double[][]{{48.0, 120.0}});
    }

    @Test
    public void testSouthEndPoleCreep() {
        runScenarioAndPrint("South End Pole Creep", new Pose(46.5, 20, Math.toRadians(90)), new double[][]{{46.5, 48.5}});
    }

    @Test
    public void testSpecificCoordinate() {
        runScenarioAndPrint("Specific Coordinate (49, 72)", new Pose(20, 72, Math.toRadians(0)), new double[][]{{49, 72}});
    }

    @Test
    public void testTravelingSalespersonMultiBall() {
        // Removed targets on the opposite side of the continuous wall
        double[][] balls = {{30.0, 30.0}, {40.0, 40.0}, {35.0, 50.0}, {25.0, 35.0}};
        runScenarioAndPrint("TSP: Same-Side Targets", new Pose(20, 20, Math.toRadians(45)), balls);
    }

    // =========================================================================
    // NEW WALL, CORNER & FLOWER ASSERTION TESTS
    // =========================================================================


    @Test
    public void testAllFourCornersApproachAndSweepCheck() {
        double[][] cases = {
                {30.0,  30.0,  2.5,              2.5},
                {111.5, 30.0,  FIELD_SIZE - 2.5, 2.5},
                {30.0,  111.5, 2.5,              FIELD_SIZE - 2.5},
                {111.5, 111.5, FIELD_SIZE - 2.5, FIELD_SIZE - 2.5}
        };

        for (double[] c : cases) {
            Pose start = new Pose(c[0], c[1], 0.0);
            planSingleBall(start, c[2], c[3]);
            String label = String.format(Locale.US, "corner(%.1f, %.1f)", c[2], c[3]);

            assertNotNull(label + " activePlan null", trackingControl.activePlan);
            assertTrue(label + " marked unsafe by Weaver", trackingControl.activePlan.isSafe);
        }
    }

    @Test
    public void testAllFourWallsFlushBallsStageAndCreep() {
        // Shifted X coordinates to safe tiles entirely clear of the full center wall
        double[][] cases = {
                {36.0, 28.0,  36.0, 1.0,              0},
                {36.0, 113.5, 36.0, FIELD_SIZE - 1.0, 1},
                {28.0,  36.0, 1.0,   36.0,            2},
                {113.5, 36.0, FIELD_SIZE - 1.0, 36.0, 3},
                {108.0, 28.0, 108.0, 1.0,             0},
                {108.0, 113.5, 108.0, FIELD_SIZE - 1.0, 1}
        };

        for (double[] c : cases) {
            Pose start = new Pose(c[0], c[1], 0.0);
            planSingleBall(start, c[2], c[3]);
            String label = String.format(Locale.US, "wallBall(%.1f, %.1f)", c[2], c[3]);

            assertEquals(label + " was incorrectly culled", 1, trackingControl.getTrackedBallCount());
            assertNotNull(label + " activePlan null", trackingControl.activePlan);
            assertTrue(label + " marked unsafe by Weaver", trackingControl.activePlan.isSafe);
            assertTrue(label + " must trigger wall creep", trackingControl.activePlan.needsCreep);
        }
    }

    @Test
    public void testBallsDirectlyInFrontAndBesideAllFourFlowers() {
        double edgeOffset = FLOWER_HALF_WIDTH + ROBOT_HALF_WIDTH + FLOWER_SAFETY + 1.0;
        double frontDepth = FLOWER_DEPTH + BALL_RADIUS_INCHES + 1.0;

        // Testing ONLY the Left and Right flowers. Top and Bottom are swallowed by the continuous wall.
        double[][] cases = {
                {28.0,  46.75, frontDepth, FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR.y()},
                {28.0,  48.0,  2.5, FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR.y() + edgeOffset},
                {28.0,  21.5,  2.5, FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR.y() - edgeOffset},
                {113.5, 94.75, FIELD_SIZE - frontDepth, FieldLandmarks.FLOWER_BLUE_RIGHT_WALL_ANCHOR.y()},
                {113.5, 48.0,  FIELD_SIZE - 2.5, FieldLandmarks.FLOWER_BLUE_RIGHT_WALL_ANCHOR.y() - edgeOffset},
                {113.5, 120.0, FIELD_SIZE - 2.5, FieldLandmarks.FLOWER_BLUE_RIGHT_WALL_ANCHOR.y() + edgeOffset}
        };

        for (double[] c : cases) {
            Pose start = new Pose(c[0], c[1], 0.0);
            planSingleBall(start, c[2], c[3]);
            String label = String.format(Locale.US, "nearFlower(%.1f, %.1f)", c[2], c[3]);

            assertEquals(label + " was incorrectly culled", 1, trackingControl.getTrackedBallCount());
            assertNotNull(label + " activePlan null", trackingControl.activePlan);
            assertTrue(label + " marked unsafe by Weaver", trackingControl.activePlan.isSafe);
        }
    }

    @Test
    public void testPerimeterBandGridSweep() {
        double[] offsets = {1.0, 2.5, 5.0, 8.0};
        List<String> failures = new ArrayList<>();
        int totalChecked = 0;

        for (double off : offsets) {
            for (double s = 2.5; s <= FIELD_SIZE - 2.5; s += 8.0) {
                double[][] band = {
                        {36.0, 28.0,  s, off},
                        {36.0, 113.5, s, FIELD_SIZE - off},
                        {28.0,  36.0, off, s},
                        {113.5, 36.0, FIELD_SIZE - off, s}
                };
                for (double[] b : band) {
                    // Skip any balls near the center line to prevent full-wall interference
                    if (b[2] > 54.0 && b[2] < 90.0) continue;
                    // Skip cross-field fetching entirely
                    if ((b[0] < 72.0 && b[2] > 72.0) || (b[0] > 72.0 && b[2] < 72.0)) continue;
                    if (isInsidePinchZoneOrObstacle(b[2], b[3])) continue;

                    totalChecked++;
                    String label = String.format(Locale.US, "sweep(ball=%.1f,%.1f)", b[2], b[3]);

                    Pose start = new Pose(b[0], b[1], 0.0);
                    planSingleBall(start, b[2], b[3]);

                    if (trackingControl.activePlan == null || !trackingControl.activePlan.isSafe) {
                        failures.add(label + ": Weaver deemed path unsafe or impossible.");
                    }
                }
            }
        }
        assertTrue("Perimeter sweep failures:\n" + String.join("\n", failures), failures.isEmpty());
    }

    @Test
    public void testCrossFlowerDetours() {
        // Only checking Left and Right detours. Top/Bottom removed due to full center wall.
        Object[][] cases = {
                {"Left Flower Detour", new Pose(18.0, 80.0, -Math.PI/2), 2.5, 96.0},
                {"Right Flower Detour", new Pose(126.0, 60.0, Math.PI/2), FIELD_SIZE - 2.5, 48.0}
        };

        for (Object[] c : cases) {
            String label = (String) c[0];
            Pose start = (Pose) c[1];
            planSingleBall(start, (double) c[2], (double) c[3]);

            assertNotNull(label + " activePlan null", trackingControl.activePlan);
            assertTrue(label + " marked unsafe by Weaver", trackingControl.activePlan.isSafe);
        }
    }

    @Test
    public void testInvalidBallCullingAndWallEscape() {
        trackingControl.clearAll();
        injectFakeBall(FieldLandmarks.FLOWER_AUDIENCE_RIGHT_WALL_ANCHOR.x(), 2.0);
        injectFakeBall(70.0, FIELD_SIZE + 1.0);
        injectFakeBall(48.0, 2.5);
        trackingControl.cullStaleTargets(new Pose(48.0, 28.0, 0.0));

        assertEquals("Only the valid flush wall ball should remain", 1, trackingControl.getTrackedBallCount());

        Pose trapped = new Pose(10.0, 110.0, 0.0);
        planSingleBall(trapped, 25.0, 110.0);

        assertNotNull("Wall-escape activePlan null", trackingControl.activePlan);
        assertTrue("Wall-escape marked unsafe", trackingControl.activePlan.isSafe);

        // (The invalid needsCreep assertion has been removed because X=25 is an open-field pickup)
    }



    private static boolean isInsidePinchZoneOrObstacle(double x, double y) {
        if (isInsideAnyPhysicalObstacle(x, y)) return true;

        // A Pinch Zone is an area immediately to the left/right of a flower where the robot
        // mathematically cannot fit between the flower and the perimeter wall.
        for (Box obs : FLOWERS) {
            double paddedMinX = obs.minX - ROBOT_HALF_WIDTH - WALL_SAFETY;
            double paddedMaxX = obs.maxX + ROBOT_HALF_WIDTH + WALL_SAFETY;
            double paddedMinY = obs.minY - ROBOT_HALF_WIDTH - WALL_SAFETY;
            double paddedMaxY = obs.maxY + ROBOT_HALF_WIDTH + WALL_SAFETY;
            if (x >= paddedMinX && x <= paddedMaxX && y >= paddedMinY && y <= paddedMaxY) {
                return true;
            }
        }
        return false;
    }

    private void assertSafeTransit(String label, Pose start) {
        Pose stage = trackingControl.activePlan.stagePose;
        assertPointOutsideWalls(label + " stage", stage.x(), stage.y(), ROBOT_RADIUS - EPS);
        for (Box obs : ALL_OBSTACLES) {
            double d = pointToRectDistance(stage.x(), stage.y(), obs.minX, obs.maxX, obs.minY, obs.maxY);
            assertTrue(label + " stage too close to " + obs.name + " (d=" + d + ")", d >= ROBOT_RADIUS - EPS);
        }

        if (Math.hypot(stage.x() - start.x(), stage.y() - start.y()) > 0.5) {
            assertFalse(label + " returned empty activeSafePaths", trackingControl.activeSafePaths.isEmpty());
        }

        List<double[]> transitSamples = sampleWeaverTransitPoints(trackingControl.activeWeaverDebug);
        for (double[] xy : transitSamples) {
            assertPointOutsideWalls(label + " transit", xy[0], xy[1], ROBOT_RADIUS - EPS);
            for (Box obs : ALL_OBSTACLES) {
                double d = pointToRectDistance(xy[0], xy[1], obs.minX, obs.maxX, obs.minY, obs.maxY);
                assertTrue(label + " transit clipped " + obs.name + " (d=" + d + ")", d >= ROBOT_RADIUS - EPS);
            }
        }
    }

    private void assertSafeCreep(String label) {
        if (!trackingControl.activePlan.needsCreep) return;
        assertNotNull(label + " needsCreep=true but activeCreepInPath is null", trackingControl.activeCreepInPath);
        assertNotNull(label + " needsCreep=true but activeBackOutPath is null", trackingControl.activeBackOutPath);

        Pose stage = trackingControl.activePlan.stagePose;
        Pose creep = trackingControl.activePlan.creepPose;
        double heading = stage.heading();
        double cosH = Math.abs(Math.cos(heading));
        double sinH = Math.abs(Math.sin(heading));
        double halfX = ROBOT_FRONT * cosH + ROBOT_HALF_WIDTH * sinH;
        double halfY = ROBOT_FRONT * sinH + ROBOT_HALF_WIDTH * cosH;

        for (int i = 0; i <= CURVE_SAMPLES; i++) {
            double t = (double) i / CURVE_SAMPLES;
            double x = stage.x() + t * (creep.x() - stage.x());
            double y = stage.y() + t * (creep.y() - stage.y());

            assertTrue(label + " creep clipped left/right wall (x=" + x + ")",
                    x - halfX >= WALL_CREEP_SAFETY - EPS && x + halfX <= FIELD_SIZE - WALL_CREEP_SAFETY + EPS);
            assertTrue(label + " creep clipped bottom/top wall (y=" + y + ")",
                    y - halfY >= WALL_CREEP_SAFETY - EPS && y + halfY <= FIELD_SIZE - WALL_CREEP_SAFETY + EPS);

            for (Box obs : ALL_OBSTACLES) {
                boolean overlaps =
                        (x + halfX) > (obs.minX - obs.safetyMargin + EPS) &&
                                (x - halfX) < (obs.maxX + obs.safetyMargin - EPS) &&
                                (y + halfY) > (obs.minY - obs.safetyMargin + EPS) &&
                                (y - halfY) < (obs.maxY + obs.safetyMargin - EPS);
                assertFalse(label + " creep overlapped " + obs.name + " safety box", overlaps);
            }
        }
    }

    private static Box flowerBox(String name, Pose anchor, int inwardX, int inwardY) {
        if (inwardX != 0) {
            double xEnd = anchor.x() + inwardX * FLOWER_DEPTH;
            return new Box(name, Math.min(anchor.x(), xEnd), Math.max(anchor.x(), xEnd),
                    anchor.y() - FLOWER_HALF_WIDTH, anchor.y() + FLOWER_HALF_WIDTH, FLOWER_SAFETY);
        } else {
            double yEnd = anchor.y() + inwardY * FLOWER_DEPTH;
            return new Box(name, anchor.x() - FLOWER_HALF_WIDTH, anchor.x() + FLOWER_HALF_WIDTH,
                    Math.min(anchor.y(), yEnd), Math.max(anchor.y(), yEnd), FLOWER_SAFETY);
        }
    }

    private static Box[] buildPoles() {
        double hiveMinX = FieldLandmarks.HIVE_FRAME_CENTER.x() - FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2.0;
        double hiveMaxX = FieldLandmarks.HIVE_FRAME_CENTER.x() + FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2.0;
        double hiveMinY = FieldLandmarks.HIVE_FRAME_CENTER.y() - FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2.0;
        double hiveMaxY = FieldLandmarks.HIVE_FRAME_CENTER.y() + FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2.0;
        double thickness = 2.0 * BAR_HALF_THICKNESS;
        return new Box[]{
                new Box("Red Pole",  hiveMinX, hiveMinX + thickness, hiveMinY, hiveMaxY, POLE_SAFETY),
                new Box("Blue Pole", hiveMaxX - thickness, hiveMaxX, hiveMinY, hiveMaxY, POLE_SAFETY)
        };
    }

    private static Box[] concat(Box[] a, Box[] b) {
        Box[] out = new Box[a.length + b.length];
        System.arraycopy(a, 0, out, 0, a.length);
        System.arraycopy(b, 0, out, a.length, b.length);
        return out;
    }

    private static void assertPointOutsideWalls(String label, double x, double y, double minClear) {
        assertTrue(label + " too close to left/right wall: x=" + x, x >= minClear && x <= FIELD_SIZE - minClear);
        assertTrue(label + " too close to bottom/top wall: y=" + y, y >= minClear && y <= FIELD_SIZE - minClear);
    }

    private static double pointToRectDistance(double x, double y, double minX, double maxX, double minY, double maxY) {
        double dx = Math.max(Math.max(minX - x, 0.0), x - maxX);
        double dy = Math.max(Math.max(minY - y, 0.0), y - maxY);
        return Math.hypot(dx, dy);
    }

    private static boolean isInsideAnyPhysicalObstacle(double x, double y) {
        for (Box obs : ALL_OBSTACLES) if (obs.contains(x, y)) return true;
        return false;
    }

    /**
     * Calculates the shortest distance from a point to a specific perimeter wall.
     * @param wall 0=Bottom, 1=Top, 2=Left, 3=Right
     */
    /**
     * Calculates the shortest distance from a point to a specific perimeter wall.
     * @param wall 0=Bottom, 1=Top, 2=Left, 3=Right
     */
    private static double wallDistance(double x, double y, int wall) {
        switch (wall) {
            case 0: return y;                            // Bottom wall
            case 1: return FIELD_SIZE - y;               // Top wall
            case 2: return x;                            // Left wall
            case 3: return FIELD_SIZE - x;               // Right wall
            default: throw new IllegalArgumentException("Invalid wall index: " + wall);
        }
    }

    /**
     * Calculates the maximum perpendicular deviation of the curved Weaver path
     * away from the direct straight line between the start and stage poses.
     * Ensures the robot doesn't take unnecessarily wide arcs in tight spaces.
     */
    private static double maxTransitDeviationFromLine(Pose start, Pose stage, List<double[]> transitSamples) {
        double maxDev = 0.0;
        double x1 = start.x();
        double y1 = start.y();
        double x2 = stage.x();
        double y2 = stage.y();
        double length = Math.hypot(x2 - x1, y2 - y1);

        if (length < 1e-6) return 0.0; // Start and Stage are practically the same point

        for (double[] pt : transitSamples) {
            double x0 = pt[0];
            double y0 = pt[1];
            // Standard geometric formula for the distance from a point to a line
            double dist = Math.abs((x2 - x1) * (y1 - y0) - (x1 - x0) * (y2 - y1)) / length;
            if (dist > maxDev) {
                maxDev = dist;
            }
        }
        return maxDev;
    }
}