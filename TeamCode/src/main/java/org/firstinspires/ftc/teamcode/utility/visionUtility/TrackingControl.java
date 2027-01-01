package org.firstinspires.ftc.teamcode.utility.visionUtility;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.CompletableFuture;

    // =========================================================================
    // TABLE OF CONTENTS:
    //      1. CONSTANTS & CONFIGURATION
    //      2. INNER DATA CLASSES
    //      3. STATIC FIELD GEOMETRY & ZONES
    //      4. STATE & SINGLETON PATTERN
    //      5. GETTERS, SETTERS & DEBUG
    //      6. VISION TRACKING MEMORY (Memory & Filtering)
    //      7. AUTO-FETCH CORE
    //      8. APPROACH PLANNING MATH
    //      9. LOW-LEVEL GEOMETRY UTILITIES
    // =========================================================================


public class TrackingControl {

    // =========================================================================
    // 1. CONSTANTS & CONFIGURATION
    // =========================================================================

    private static final double FIELD_SIZE_INCHES = FieldLandmarks.FIELD_SIZE_INCHES;
    private static final int MAX_INTAKE_CAPACITY = 4;
    private static final int INTAKE_TIMEOUT_MS = 3000;
    private static final double INTAKE_HEADING_OFFSET_RAD = 0.0;
    private static final double INTAKE_STANDOFF_INCHES = 8.0;

    private static final double ROBOT_FRONT_TO_CENTER_INCHES = 8.5;
    private static final double ROBOT_BACK_TO_CENTER_INCHES  = 8.5;
    private static final double ROBOT_HALF_LENGTH_INCHES = Math.max(ROBOT_FRONT_TO_CENTER_INCHES, ROBOT_BACK_TO_CENTER_INCHES);
    private static final double ROBOT_HALF_WIDTH_INCHES = 7.23;
    private static final double BEZIER_TRIGGER_DISTANCE_INCHES = 10; // 17.0 in (one full robot length)

    // FIX: Define true diagonal for safe obstacle padding
    private static final double ROBOT_CORNER_RADIUS_INCHES = Math.hypot(ROBOT_HALF_LENGTH_INCHES, ROBOT_HALF_WIDTH_INCHES);

    private static final double BAR_HALF_THICKNESS_INCHES = 1.0;
    private static final double FLOWER_HALF_WIDTH_INCHES = 1.875;
    private static final double FLOWER_DEPTH_INCHES = 3.5;
    public static final double BALL_RADIUS_INCHES = 2.5;

    // Safety margins
    private static final double STRAIGHT_POLE_SAFETY_INCHES = 0.34; // Sums to 11.5 with corner radius
    private static final double FLOWER_SAFETY_INCHES = 0.34;
    private static final double WALL_SAFETY_INCHES = 0.34;
    private static final double WALL_CREEP_SAFETY_INCHES = 0.25;
    private static final double ZONE_MARGIN_INCHES = 0.5;

    public static final double MIDFIELD_LINE_SAFETY_INCHES = 0.34;
    public static final double MIDFIELD_LINE_HALF_THICKNESS_INCHES = 0.5;
    public static final double MIDFIELD_X_INCHES = 72.0;

    // FIX: All stage clearances now use circumscribed corner radius (~11.16") so robot can spin anywhere it stages
    public static final double MIDFIELD_LINE_CLEARANCE_INCHES = ROBOT_CORNER_RADIUS_INCHES + MIDFIELD_LINE_SAFETY_INCHES;
    private static final double WALL_STAGE_CLEARANCE_INCHES = ROBOT_CORNER_RADIUS_INCHES + WALL_SAFETY_INCHES;
    private static final double POLE_STAGE_CLEARANCE_INCHES = ROBOT_CORNER_RADIUS_INCHES + STRAIGHT_POLE_SAFETY_INCHES;
    private static final double FLOWER_STAGE_CLEARANCE_INCHES = ROBOT_CORNER_RADIUS_INCHES + FLOWER_SAFETY_INCHES;

    private static final double CORNER_SQUARE_UP_ZONE_INCHES = WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES;
    private static final double CORNER_WALL_TIE_TOLERANCE_INCHES = 2.0;
    private static final double CORNER_FLUSH_BALL_THRESHOLD_INCHES = BALL_RADIUS_INCHES + 2.0;

    private static final double ROBOT_AVG_SPEED_IPS = 40.0;
    private static final double MIN_CREEP_INCHES = 0.25;
    private static final double GAP_EXIT_CLEARANCE_INCHES = 5.0;

    // --- CULLING CONSTANTS ---
    private static final double MERGE_DISTANCE_INCHES = 3.5;
    private static final double MAX_MERGE_DISTANCE_INCHES = 4.5;
    private static final double DUPLICATE_IN_FRAME_INCHES = 1.5;
    private static final double MAX_VALID_BALL_SPEED_IPS = 20.0;
    private static final double MAX_PREDICTION_DT_SEC = 0.25;
    private static final double POINT_MATCH_TOLERANCE_INCHES = 0.5;
    private static final double POINT_DEDUP_TOLERANCE_INCHES = 0.05;
    private static final long MAX_TARGET_AGE_MS = 5000;
    private static final double CAMERA_FOV_HALF_ANGLE_RAD = Math.toRadians(32.0);
    private static final double CAMERA_HEADING_OFFSET_RAD = 0.0;
    private static final double CAMERA_MAX_RANGE_INCHES = 92.0;
    private static final double CAMERA_MIN_RANGE_INCHES = 20.0;
    private static final long FOV_GRACE_PERIOD_MS = 1500;

    private static final long PREVIEW_INTERVAL_MS = 250;
    private static final Object WEAVER_LOCK = new Object();


    // =========================================================================
    // 2. INNER DATA CLASSES
    // =========================================================================

    public static class ApproachPlan {
        public final Pose stagePose;
        public final Pose controlPose;
        public final Pose sweepPose;
        public final Pose creepPose;
        public final boolean needsSweep;
        public final boolean needsCreep;
        public final boolean isSafe;

        // Constructor for sweeping wall curves
        ApproachPlan(Pose stagePose, Pose controlPose, Pose sweepPose, Pose creepPose, boolean needsSweep, boolean needsCreep, boolean isSafe) {
            this.stagePose = stagePose;
            this.controlPose = controlPose;
            this.sweepPose = sweepPose;
            this.creepPose = creepPose;
            this.needsSweep = needsSweep;
            this.needsCreep = needsCreep;
            this.isSafe = isSafe;
        }

        // Standard constructor for normal balls
        ApproachPlan(Pose stagePose, Pose creepPose, boolean needsCreep, boolean isSafe) {
            this(stagePose, null, null, creepPose, false, needsCreep, isSafe);
        }
    }

    private static final class BallSnapshot {
        final double x, y, vx, vy;
        BallSnapshot(double x, double y, double vx, double vy) {
            this.x = x;
            this.y = y;
            this.vx = vx;
            this.vy = vy;
        }
    }

    private static final class MatchCandidate {
        final int detIdx;
        final int trackIdx;
        final double dist;
        MatchCandidate(int detIdx, int trackIdx, double dist) {
            this.detIdx = detIdx;
            this.trackIdx = trackIdx;
            this.dist = dist;
        }
    }


    // =========================================================================
    // 3. STATIC FIELD GEOMETRY & ZONES
    // =========================================================================

    private static class PoleRect {
        final double centerX;
        final double physMinX, physMaxX, physMinY, physMaxY;
        final double mathMinX, mathMaxX, mathMinY, mathMaxY;
        final PolygonZone weaverZone;

        PoleRect(double physMinX, double physMaxX, double physMinY, double physMaxY, double shaveRight, double shaveLeft) {
            this.physMinX = physMinX;
            this.physMaxX = physMaxX;
            this.physMinY = physMinY;
            this.physMaxY = physMaxY;
            this.centerX = (physMinX + physMaxX) / 2.0;

            // Apply the artificial length padding ONLY to the math bounds here
            this.mathMinX = physMinX - POLE_STAGE_CLEARANCE_INCHES + shaveLeft;
            this.mathMaxX = physMaxX + POLE_STAGE_CLEARANCE_INCHES - shaveRight;
            this.mathMinY = physMinY - POLE_STAGE_CLEARANCE_INCHES - POLE_LENGTH_PADDING_INCHES;
            this.mathMaxY = physMaxY + POLE_STAGE_CLEARANCE_INCHES + POLE_LENGTH_PADDING_INCHES;

            // CLOCKWISE WINDING ORDER
            this.weaverZone = new PolygonZone(
                new Point(mathMinX, mathMinY),
                new Point(mathMaxX, mathMinY),
                new Point(mathMaxX, mathMaxY),
                new Point(mathMinX, mathMaxY)
            );
        }

        boolean containsInZone(double x, double y) {
            return isInsideRect(x, y, mathMinX, mathMaxX, mathMinY, mathMaxY);
        }
    }

    private static class StaticObstacleZone {
        final double physMinX, physMaxX, physMinY, physMaxY;
        final double mathMinX, mathMaxX, mathMinY, mathMaxY;
        final double clearanceInches;
        final PolygonZone weaverZone;

        StaticObstacleZone(double physMinX, double physMaxX, double physMinY, double physMaxY, double fullClearanceInches) {
            this.physMinX = physMinX;
            this.physMaxX = physMaxX;
            this.physMinY = physMinY;
            this.physMaxY = physMaxY;
            this.clearanceInches = fullClearanceInches;

            this.mathMinX = physMinX - clearanceInches;
            this.mathMaxX = physMaxX + clearanceInches;
            this.mathMinY = physMinY - clearanceInches;
            this.mathMaxY = physMaxY + clearanceInches;

            // COUNTER-CLOCKWISE WINDING ORDER (Required by Weaver)
            this.weaverZone = new PolygonZone(
                new Point(mathMinX, mathMinY), // Bottom-Left
                new Point(mathMaxX, mathMinY), // Bottom-Right
                new Point(mathMaxX, mathMaxY), // Top-Right
                new Point(mathMinX, mathMaxY)  // Top-Left
            );
        }
    }

    private static StaticObstacleZone flowerFromWallAnchor(Pose anchor, int inwardX, int inwardY) {
        double minX, maxX, minY, maxY;
        if (inwardX != 0) {
            double xEnd = anchor.x() + inwardX * FLOWER_DEPTH_INCHES;
            minX = Math.min(anchor.x(), xEnd);
            maxX = Math.max(anchor.x(), xEnd);
            minY = anchor.y() - FLOWER_HALF_WIDTH_INCHES;
            maxY = anchor.y() + FLOWER_HALF_WIDTH_INCHES;
        } else {
            double yEnd = anchor.y() + inwardY * FLOWER_DEPTH_INCHES;
            minX = anchor.x() - FLOWER_HALF_WIDTH_INCHES;
            maxX = anchor.x() + FLOWER_HALF_WIDTH_INCHES;
            minY = Math.min(anchor.y(), yEnd);
            maxY = Math.max(anchor.y(), yEnd);
        }
        return new StaticObstacleZone(minX, maxX, minY, maxY, FLOWER_STAGE_CLEARANCE_INCHES);
    }

    private static StaticObstacleZone[] combineStaticObstacles(StaticObstacleZone[] a, StaticObstacleZone[] b) {
        StaticObstacleZone[] result = new StaticObstacleZone[a.length + b.length];
        System.arraycopy(a, 0, result, 0, a.length);
        System.arraycopy(b, 0, result, a.length, b.length);
        return result;
    }

    private static final double HIVE_MIN_X = FieldLandmarks.HIVE_FRAME_CENTER.x() - FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2.0;
    private static final double HIVE_MAX_X = FieldLandmarks.HIVE_FRAME_CENTER.x() + FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2.0;
    private static final double HIVE_MIN_Y = FieldLandmarks.HIVE_FRAME_CENTER.y() - FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2.0;
    private static final double HIVE_MAX_Y = FieldLandmarks.HIVE_FRAME_CENTER.y() + FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2.0;
    private static final double POLE_THICKNESS_INCHES = 2.0 * BAR_HALF_THICKNESS_INCHES;
    private static final double DOORWAY_INFLATION_INCHES = 2.0;
    private static final double POLE_LENGTH_PADDING_INCHES = 2.5;

    // Pass the exact unpadded HIVE coordinates as the physical bounds
    private static final PoleRect RED_POLE_RECT = new PoleRect(
        HIVE_MIN_X, HIVE_MIN_X + POLE_THICKNESS_INCHES, HIVE_MIN_Y, HIVE_MAX_Y,
        DOORWAY_INFLATION_INCHES, 0.0
    );

    private static final PoleRect BLUE_POLE_RECT = new PoleRect(
        HIVE_MAX_X - POLE_THICKNESS_INCHES, HIVE_MAX_X, HIVE_MIN_Y, HIVE_MAX_Y,
        0.0, DOORWAY_INFLATION_INCHES
    );
    private static final PoleRect[] POLES = {RED_POLE_RECT, BLUE_POLE_RECT};

    private static final StaticObstacleZone WALL_BOTTOM = new StaticObstacleZone(-10, FIELD_SIZE_INCHES + 10, -10, 0, WALL_STAGE_CLEARANCE_INCHES);
    private static final StaticObstacleZone WALL_TOP = new StaticObstacleZone(-10, FIELD_SIZE_INCHES + 10, FIELD_SIZE_INCHES, FIELD_SIZE_INCHES + 10, WALL_STAGE_CLEARANCE_INCHES);
    private static final StaticObstacleZone WALL_LEFT = new StaticObstacleZone(-10, 0, 0, FIELD_SIZE_INCHES, WALL_STAGE_CLEARANCE_INCHES);
    private static final StaticObstacleZone WALL_RIGHT = new StaticObstacleZone(FIELD_SIZE_INCHES, FIELD_SIZE_INCHES + 10, 0, FIELD_SIZE_INCHES, WALL_STAGE_CLEARANCE_INCHES);
    private static final StaticObstacleZone[] WALLS = {WALL_BOTTOM, WALL_TOP, WALL_LEFT, WALL_RIGHT};

    private static final StaticObstacleZone[] FLOWERS = {
        flowerFromWallAnchor(FieldLandmarks.FLOWER_AUDIENCE_RIGHT_WALL_ANCHOR,  0,  1),
        flowerFromWallAnchor(FieldLandmarks.FLOWER_REAR_LEFT_WALL_ANCHOR,       0, -1),
        flowerFromWallAnchor(FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR,       1,  0),
        flowerFromWallAnchor(FieldLandmarks.FLOWER_BLUE_RIGHT_WALL_ANCHOR,     -1,  0)
    };

    private static final StaticObstacleZone[] ALL_STATIC_OBSTACLES = combineStaticObstacles(WALLS, FLOWERS);

    private static final StaticObstacleZone FULL_MIDFIELD_LINE = new StaticObstacleZone(
        MIDFIELD_X_INCHES - MIDFIELD_LINE_HALF_THICKNESS_INCHES,
        MIDFIELD_X_INCHES + MIDFIELD_LINE_HALF_THICKNESS_INCHES,
        -10.0, FIELD_SIZE_INCHES + 10.0,
        MIDFIELD_LINE_CLEARANCE_INCHES
    );
    private static final StaticObstacleZone[] MIDFIELD_LINES = {FULL_MIDFIELD_LINE};


    // =========================================================================
    // 4. STATE & SINGLETON PATTERN
    // =========================================================================

    private static TrackingControl instance;
    private final Robot robot;

    public FollowerManager followerManager;
    public Follower follower;

    private final List<DetectedBall> trackedBalls = new ArrayList<>();
    private boolean isAuto = true;
    private Alliance alliance = Alliance.RED;
    private boolean isAutoFetching = false;
    private int fetchedCount = 0;
    private int activeFetchLimit = MAX_INTAKE_CAPACITY;
    private volatile boolean midfieldObstacleEnabled = false;

    // --- DEBUG & STATUS STATE ---
    private volatile Path previewPath = null;
    private volatile List<Pose> previewSequence = Collections.emptyList();
    private volatile String lastError = "NONE";
    private DetectedBall activeBall = null;
    public String lastPathStatus = "IDLE";
    public volatile String lastSweepDebug = "NONE";
    private long lastPlanTimeMs = 0;
    private long lastPreviewTime = 0;
    private volatile boolean isPreviewCalculating = false;

    // --- EXPOSED VARIABLES FOR JUNIT TESTING ---
    public ApproachPlan activePlan = null;
    public List<Path> activeSafePaths = new ArrayList<>();
    public Path activeCreepInPath = null;
    public Path activeBackOutPath = null;
    public String activeWeaverDebug = "";

    private TrackingControl(Robot robot, FollowerManager followerManager) {
        this.robot = robot;
        this.followerManager = followerManager;
        this.follower = followerManager.follower();
    }

    private TrackingControl(Robot robot, Follower follower) {
        this.robot = robot;
        this.followerManager = null;
        this.follower = follower;
    }

    public static void initialize(Robot robot, FollowerManager followerManager) {
        instance = new TrackingControl(robot, followerManager);
    }

    public static void initialize(Robot robot, Follower follower) {
        instance = new TrackingControl(robot, follower);
    }

    public static TrackingControl getInstance() {
        if (instance == null) throw new IllegalStateException("TrackingControl not initialized!");
        return instance;
    }


    // =========================================================================
    // 5. GETTERS, SETTERS & DEBUG
    // =========================================================================

    public void setGameState(boolean isAuto, Alliance alliance) {
        this.isAuto = isAuto;
        this.alliance = alliance;
    }

    public void setMidfieldObstacleEnabled(boolean enabled) {
        if (this.midfieldObstacleEnabled != enabled) {
            this.midfieldObstacleEnabled = enabled;
            this.previewPath = null;
            this.previewSequence = Collections.emptyList();
            this.activePlan = null;
            this.activeSafePaths.clear();
            this.activeCreepInPath = null;
            this.activeBackOutPath = null;
            this.activeWeaverDebug = "";
        }
    }

    public boolean isMidfieldObstacleEnabled() { return midfieldObstacleEnabled; }
    public void toggleMidfieldObstacle() { setMidfieldObstacleEnabled(!midfieldObstacleEnabled); }
    public void setFetchLimit(int maxBalls) { this.activeFetchLimit = Math.max(1, Math.min(maxBalls, MAX_INTAKE_CAPACITY)); }
    public boolean isAutoFetching() { return isAutoFetching || (robot.activeAutoCommand != null && robot.activeAutoCommand.isScheduled()); }
    public int getTrackedBallCount() { return trackedBalls.size(); }
    public Path getPreviewPath() { return previewPath; }
    public List<Pose> getPreviewSequence() { return previewSequence; }
    public String getLastError() { return lastError; }
    public List<DetectedBall> getTrackedBalls() { return new ArrayList<>(trackedBalls); }

    public void clearAll() {
        trackedBalls.clear();
        previewPath = null;
        previewSequence = Collections.emptyList();
        fetchedCount = 0;
        activePlan = null;
        activeBall = null;
        activeSafePaths.clear();
        activeCreepInPath = null;
        activeBackOutPath = null;
        activeWeaverDebug = "";
        lastPathStatus = "IDLE";
        lastError = "NONE";
    }

    public String getPathingDebugReport() {
        StringBuilder sb = new StringBuilder();
        sb.append("Status: ").append(lastPathStatus)
            .append(" | AutoFetch: ").append(isAutoFetching)
            .append(" | MidfieldObs: ").append(midfieldObstacleEnabled)
            .append(" | Remaining: ").append(getRemainingCapacity())
            .append(" | Tracked: ").append(trackedBalls.size()).append("\n");

        if (activeBall != null && activePlan != null) {
            sb.append(String.format(java.util.Locale.US, "Active Ball: (%.1f, %.1f) v=(%.1f, %.1f) conf=%.2f\n",
                activeBall.getGlobalX(), activeBall.getGlobalY(), activeBall.vx, activeBall.vy, activeBall.getConfidence()));
            sb.append(String.format(java.util.Locale.US, "Stage Pose: (%.1f, %.1f, %.1f deg) | Needs Creep: %b | Safe: %b\n",
                activePlan.stagePose.x(), activePlan.stagePose.y(), Math.toDegrees(activePlan.stagePose.heading()), activePlan.needsCreep, activePlan.isSafe));
        }

        sb.append("Preview Sequence (").append(previewSequence.size()).append("): ");
        for (int i = 0; i < previewSequence.size(); i++) {
            Pose p = previewSequence.get(i);
            sb.append(String.format(java.util.Locale.US, "#%d(%.1f,%.1f) ", i + 1, p.x(), p.y()));
        }
        sb.append("\nLast Plan Age: ").append(lastPlanTimeMs == 0 ? "N/A" : (System.currentTimeMillis() - lastPlanTimeMs) + " ms")
            .append(" | Last Error: ").append(lastError);
        return sb.toString();
    }


    // =========================================================================
    // 6. VISION TRACKING MEMORY (Memory & Filtering)
    // =========================================================================

    public void processDetections(List<DetectedBall> frameDetections) {
        if (frameDetections == null || frameDetections.isEmpty()) return;

        // 1. Filter to valid pollen within bounds
        List<DetectedBall> valid = new ArrayList<>();
        for (DetectedBall det : frameDetections) {
            if (det == null || det.getType() != DetectedBall.BallType.POLLEN) continue;
            double bx = det.getGlobalX();
            double by = det.getGlobalY();
            if (!Double.isFinite(bx) || !Double.isFinite(by)) continue;
            if (bx < -20.0 || bx > FIELD_SIZE_INCHES + 20.0 || by < -20.0 || by > FIELD_SIZE_INCHES + 20.0) continue;
            valid.add(det);
        }
        if (valid.isEmpty()) return;

        // 2. Deduplicate overlapping same-frame boxes only (keep highest confidence)
        valid.sort((a, b) -> Double.compare(b.getConfidence(), a.getConfidence()));
        List<DetectedBall> filtered = new ArrayList<>();
        for (DetectedBall det : valid) {
            boolean isDup = false;
            for (DetectedBall kept : filtered) {
                if (Math.hypot(det.getGlobalX() - kept.getGlobalX(), det.getGlobalY() - kept.getGlobalY()) < DUPLICATE_IN_FRAME_INCHES) {
                    isDup = true;
                    break;
                }
            }
            if (!isDup) filtered.add(det);
        }

        long currentTime = System.currentTimeMillis();
        int numTracks = trackedBalls.size();
        int numDets = filtered.size();

        // 3. Build all valid detection-to-track candidates and assign closest 1-to-1
        List<MatchCandidate> candidates = new ArrayList<>();
        double[] trackDt = new double[numTracks];

        for (int t = 0; t < numTracks; t++) {
            double[] pred = predictAndRadius(trackedBalls.get(t), currentTime);
            trackDt[t] = pred[3];
            for (int d = 0; d < numDets; d++) {
                DetectedBall det = filtered.get(d);
                double dist = Math.hypot(pred[0] - det.getGlobalX(), pred[1] - det.getGlobalY());
                if (dist < pred[2]) {
                    candidates.add(new MatchCandidate(d, t, dist));
                }
            }
        }

        candidates.sort(Comparator.comparingDouble(a -> a.dist));

        boolean[] detMatched = new boolean[numDets];
        boolean[] trackMatched = new boolean[numTracks];

        for (MatchCandidate c : candidates) {
            if (detMatched[c.detIdx] || trackMatched[c.trackIdx]) continue;
            detMatched[c.detIdx] = true;
            trackMatched[c.trackIdx] = true;

            DetectedBall existing = trackedBalls.get(c.trackIdx);
            DetectedBall det = filtered.get(c.detIdx);
            double dt = trackDt[c.trackIdx];

            if (dt >= 0.01) {
                double rawVx = (det.getGlobalX() - existing.getGlobalX()) / dt;
                double rawVy = (det.getGlobalY() - existing.getGlobalY()) / dt;
                existing.updatePositionAndVelocity(det.getGlobalX(), det.getGlobalY(), rawVx, rawVy);
            } else {
                existing.updatePositionAndVelocity(det.getGlobalX(), det.getGlobalY(), existing.vx, existing.vy);
            }
            existing.setConfidence(Math.max(existing.getConfidence(), det.getConfidence()));
        }

        // 4. Every unmatched detection in this frame becomes its own track
        for (int d = 0; d < numDets; d++) {
            if (!detMatched[d]) {
                trackedBalls.add(filtered.get(d));
            }
        }
    }

    public void addBall(DetectedBall newBall) {
        if (newBall == null || newBall.getType() != DetectedBall.BallType.POLLEN) return;

        double bx = newBall.getGlobalX();
        double by = newBall.getGlobalY();
        if (!Double.isFinite(bx) || !Double.isFinite(by)) return;
        if (bx < -20.0 || bx > FIELD_SIZE_INCHES + 20.0 || by < -20.0 || by > FIELD_SIZE_INCHES + 20.0) return;

        long currentTime = System.currentTimeMillis();
        int bestIdx = -1;
        double bestDist = Double.MAX_VALUE;
        double bestDt = 0.0;

        for (int i = 0; i < trackedBalls.size(); i++) {
            DetectedBall existingBall = trackedBalls.get(i);
            double[] pred = predictAndRadius(existingBall, currentTime);
            double dist = Math.hypot(pred[0] - bx, pred[1] - by);
            double dt = pred[3];

            if (dt < 0.005) {
                if (dist < DUPLICATE_IN_FRAME_INCHES) return;
                continue;
            }

            if (dist < pred[2] && dist < bestDist) {
                bestDist = dist;
                bestIdx = i;
                bestDt = dt;
            }
        }

        if (bestIdx != -1) {
            DetectedBall existingBall = trackedBalls.get(bestIdx);
            if (bestDt >= 0.01) {
                double rawVx = (bx - existingBall.getGlobalX()) / bestDt;
                double rawVy = (by - existingBall.getGlobalY()) / bestDt;
                existingBall.updatePositionAndVelocity(bx, by, rawVx, rawVy);
            } else {
                existingBall.updatePositionAndVelocity(bx, by, existingBall.vx, existingBall.vy);
            }
            existingBall.setConfidence(Math.max(existingBall.getConfidence(), newBall.getConfidence()));
            return;
        }
        trackedBalls.add(newBall);
    }

    public void cullStaleTargets(Pose robotPose) {
        long now = System.currentTimeMillis();

        trackedBalls.removeIf(ball -> {
            long age = now - ball.lastUpdateTime;
            if (age > MAX_TARGET_AGE_MS) return true;

            double bx = ball.getGlobalX();
            double by = ball.getGlobalY();

            if (bx < 0.0 || bx > FIELD_SIZE_INCHES || by < 0.0 || by > FIELD_SIZE_INCHES) {
                return true;
            }

            if (midfieldObstacleEnabled) {
                boolean isBallOnRedHalf = bx < MIDFIELD_X_INCHES;
                if (alliance == Alliance.RED && !isBallOnRedHalf) return true;
                if (alliance == Alliance.BLUE && isBallOnRedHalf) return true;

                if (robotPose != null) {
                    boolean isRobotOnRedHalf = robotPose.x() < MIDFIELD_X_INCHES;
                    if (isRobotOnRedHalf != isBallOnRedHalf) return true;
                }
            }

            for (StaticObstacleZone flower : FLOWERS) {
                if (isInsideRect(bx, by, flower.physMinX, flower.physMaxX, flower.physMinY, flower.physMaxY)) return true;
            }
            for (PoleRect pole : POLES) {
                if (isInsideRect(bx, by, pole.physMinX, pole.physMaxX, pole.physMinY, pole.physMaxY)) return true;
            }

            if (robotPose != null) {
                double dx = bx - robotPose.x();
                double dy = by - robotPose.y();
                double dist = Math.hypot(dx, dy);

                if (dist > CAMERA_MIN_RANGE_INCHES && dist < CAMERA_MAX_RANGE_INCHES) {
                    double globalAngleToBall = Math.atan2(dy, dx);
                    double cameraHeading = robotPose.heading() + CAMERA_HEADING_OFFSET_RAD;

                    double relAngle = globalAngleToBall - cameraHeading;
                    while (relAngle > Math.PI) relAngle -= 2 * Math.PI;
                    while (relAngle < -Math.PI) relAngle += 2 * Math.PI;

                    if (Math.abs(relAngle) < CAMERA_FOV_HALF_ANGLE_RAD && age > FOV_GRACE_PERIOD_MS) {
                        return !hitsAnyPhysicalPole(robotPose.x(), robotPose.y(), bx, by);
                    }
                }
            }
            return false;
        });
    }

    private double[] predictAndRadius(DetectedBall existing, long currentTime) {
        double dt = Math.max(0.0, (currentTime - existing.lastUpdateTime) / 1000.0);
        double predDt = Math.min(dt, MAX_PREDICTION_DT_SEC);

        double vx = Double.isFinite(existing.vx) ? existing.vx : 0.0;
        double vy = Double.isFinite(existing.vy) ? existing.vy : 0.0;
        double speed = Math.hypot(vx, vy);
        if (speed > MAX_VALID_BALL_SPEED_IPS) {
            vx = 0.0;
            vy = 0.0;
            speed = 0.0;
        }

        double expectedX = existing.getGlobalX() + (vx * predDt);
        double expectedY = existing.getGlobalY() + (vy * predDt);
        double dynamicMergeRadius = Math.min(
            MAX_MERGE_DISTANCE_INCHES,
            MERGE_DISTANCE_INCHES + (speed * 0.05)
        );
        return new double[]{expectedX, expectedY, dynamicMergeRadius, dt};
    }


    // =========================================================================
    // 7. AUTO-FETCH CORE
    // =========================================================================

    public void updatePreview() {
        Pose currentPose = this.follower.pose();
        cullStaleTargets(currentPose);

        int needed = getRemainingCapacity();
        if (needed <= 0 || trackedBalls.isEmpty()) {
            previewPath = null;
            previewSequence = Collections.emptyList();
            return;
        }

        long now = System.currentTimeMillis();
        if (isPreviewCalculating || (now - lastPreviewTime) < PREVIEW_INTERVAL_MS) return;

        isPreviewCalculating = true;
        lastPreviewTime = now;

        // FIX: Push the preview start pose outside all obstacles to prevent getDynamicZone from squishing the bounds
        double[] safeCoords = clampToSafeStageArea(currentPose.x(), currentPose.y(), true);
        final Pose startPose = new Pose(safeCoords[0], safeCoords[1], currentPose.heading());

        final List<BallSnapshot> targetSnapshots = new ArrayList<>(trackedBalls.size());
        for (DetectedBall b : trackedBalls) {
            targetSnapshots.add(new BallSnapshot(b.getGlobalX(), b.getGlobalY(), b.vx, b.vy));
        }
        final List<PolygonZone> activeObstacles = buildActiveObstacles(startPose);

        CompletableFuture.runAsync(() -> {
            try {
                List<Point> stagingPoints = new ArrayList<>();
                List<Pose> mappedPoses = new ArrayList<>();
                List<Point> uniqueWeaverTargets = new ArrayList<>();

                for (BallSnapshot snap : targetSnapshots) {
                    ApproachPlan plan = buildApproachPlan(startPose, snap.x, snap.y, snap.vx, snap.vy);
                    if (!plan.isSafe) continue;
                    Point pt = PedroPathingConverter.toPoint(plan.stagePose);
                    stagingPoints.add(pt);
                    mappedPoses.add(plan.stagePose);
                    if (!containsNearPoint(uniqueWeaverTargets, pt, POINT_DEDUP_TOLERANCE_INCHES)) {
                        uniqueWeaverTargets.add(pt);
                    }
                }

                if (uniqueWeaverTargets.isEmpty()) {
                    previewPath = null;
                    previewSequence = Collections.emptyList();
                    return;
                }

                PathResult fullPlan;
                synchronized (WEAVER_LOCK) {
                    Weaver.setConfig(new PathConfig().robotWidth(0.0).robotHeight(0.0).intakeWidth(0.0).clearance(0.0));
                    fullPlan = Weaver.builder()
                        .start(PedroPathingConverter.toPoint(startPose))
                        .targets(uniqueWeaverTargets.toArray(new Point[0]))
                        .obstacles(activeObstacles.toArray(new PolygonZone[0]))
                        .maxTargets(needed)
                        .build();
                }

                previewPath = PedroPathingConverter.toPath(fullPlan);

                boolean[] used = new boolean[stagingPoints.size()];
                List<Pose> seq = new ArrayList<>();
                for (Point p : fullPlan.getVisitedTargets()) {
                    int matchIdx = findMatchingPointIndex(stagingPoints, p, used);
                    if (matchIdx != -1) seq.add(mappedPoses.get(matchIdx));
                }
                previewSequence = seq;
                lastError = "NONE";

            } catch (Exception e) {
                previewPath = null;
                previewSequence = Collections.emptyList();
                lastError = "updatePreview: " + e.getMessage();
            } finally {
                isPreviewCalculating = false;
            }
        });
    }

    public void startFetching() {
        if (isAutoFetching()) return;
        isAutoFetching = true;
        fetchedCount = robot.intake.spinner.getBallCount();
        Command cmd = autoFetchRoutine();
        robot.activeAutoCommand = cmd;
        cmd.schedule();
    }

    public Command autoFetchRoutine() {
        int needed = getRemainingCapacity();
        if (needed <= 0) return instant(this::cancelFetching);

        Pose currentPose = this.follower.pose();
        cullStaleTargets(currentPose);

        java.util.List<Point> stagingPoints = new java.util.ArrayList<>();
        java.util.List<Point> uniqueWeaverTargets = new java.util.ArrayList<>();
        java.util.List<DetectedBall> mappedBalls = new java.util.ArrayList<>();
        java.util.List<ApproachPlan> mappedPlans = new java.util.ArrayList<>();

        for (DetectedBall b : trackedBalls) {
            ApproachPlan plan = buildApproachPlan(currentPose, b);
            if (!plan.isSafe) continue;
            Point pt = PedroPathingConverter.toPoint(plan.stagePose);
            stagingPoints.add(pt);
            mappedBalls.add(b);
            mappedPlans.add(plan);
            if (!containsNearPoint(uniqueWeaverTargets, pt, POINT_DEDUP_TOLERANCE_INCHES)) {
                uniqueWeaverTargets.add(pt);
            }
        }

        if (uniqueWeaverTargets.isEmpty()) {
            lastError = "autoFetch: No safe staging points (" + trackedBalls.size() + " tracked)";
            return instant(this::cancelFetching);
        }

        try {
            java.util.List<PolygonZone> activeObstacles = buildActiveObstacles(currentPose);

            PathResult fullPlan;
            synchronized (WEAVER_LOCK) {
                Weaver.setConfig(new PathConfig().robotWidth(0.0).robotHeight(0.0).intakeWidth(0.0).clearance(0.0));
                fullPlan = Weaver.builder()
                    .start(PedroPathingConverter.toPoint(currentPose))
                    .targets(uniqueWeaverTargets.toArray(new Point[0]))
                    .obstacles(activeObstacles.toArray(new PolygonZone[0]))
                    .maxTargets(needed)
                    .build();
            }

            java.util.List<Point> visited = fullPlan.getVisitedTargets();
            if (visited.isEmpty()) {
                lastError = "Weaver returned empty visited targets";
                return instant(this::cancelFetching);
            }

            int matchIdx = findMatchingPointIndex(stagingPoints, visited.get(0), null);
            if (matchIdx == -1) {
                lastError = "Could not map Weaver point back to target";
                return instant(this::cancelFetching);
            }

            final DetectedBall targetBall = mappedBalls.get(matchIdx);
            ApproachPlan approach = mappedPlans.get(matchIdx);
            Pose targetPose = new Pose(targetBall.getGlobalX(), targetBall.getGlobalY(), 0);

            activeBall = targetBall;
            activePlan = approach;
            lastPlanTimeMs = System.currentTimeMillis();

            if (approach.needsSweep) {
                lastPathStatus = "SWEEP+CREEP (" + visited.size() + " queued)";
            } else if (approach.needsCreep) {
                lastPathStatus = "STAGE+CREEP (" + visited.size() + " queued)";
            } else {
                lastPathStatus = "DIRECT_STAGE (" + visited.size() + " queued)";
            }
            lastError = "NONE";

            Pose exitPose = computeGapExitPose(currentPose, approach.stagePose);

            // FIX: If gap exit didn't trigger, ensure the robot escapes any overlapping obstacle clearances before Weaver starts
            if (exitPose == null) {
                double[] safeStart = clampToSafeStageArea(currentPose.x(), currentPose.y(), true);
                if (Math.hypot(safeStart[0] - currentPose.x(), safeStart[1] - currentPose.y()) > 0.5) {
                    exitPose = new Pose(safeStart[0], safeStart[1], currentPose.heading());
                }
            }
            Pose transitStart = (exitPose != null) ? exitPose : currentPose;

            // FIX: Rebuild the obstacles using the safe transitStart so getDynamicZone doesn't squish the padded corners!
            java.util.List<PolygonZone> transitObstacles = buildActiveObstacles(transitStart);

            PathResult singleSegment;
            synchronized (WEAVER_LOCK) {
                Weaver.setConfig(new PathConfig().robotWidth(0.0).robotHeight(0.0).intakeWidth(0.0).clearance(0.0));
                singleSegment = Weaver.builder()
                    .start(PedroPathingConverter.toPoint(transitStart))
                    .targets(stagingPoints.get(matchIdx))
                    .obstacles(transitObstacles.toArray(new PolygonZone[0]))
                    .build();
            }

            activeWeaverDebug = singleSegment.toString();
            activeSafePaths = new java.util.ArrayList<>();
            activeCreepInPath = null;
            activeBackOutPath = null;

            Path convertedPath = null;
            try {
                convertedPath = PedroPathingConverter.toPath(singleSegment);
            } catch (Exception ignored) {}

            Path safeTransitPath = null;
            if (convertedPath != null) {
                activeSafePaths.add(convertedPath);
                safeTransitPath = convertedPath.facingPoint(targetPose);
            } else {
                java.util.List<Path> parsed = extractWeaverPaths(
                    activeWeaverDebug,
                    transitStart.heading(),
                    approach.stagePose.heading()
                );

                activeSafePaths.addAll(parsed);
                if (!activeSafePaths.isEmpty()) {
                    safeTransitPath = Paths.path(activeSafePaths.toArray(new Path[0]))
                        .facingPoint(targetPose);
                }
            }

            final boolean[] captured = {false};

            Command finishAndLoop = instant(() -> {
                robot.intake.spinner.setSpinnerSpinZero();
                if (captured[0]) {
                    fetchedCount = Math.min(MAX_INTAKE_CAPACITY, fetchedCount + 1);
                }
                trackedBalls.remove(targetBall);

                if (isAutoFetching) {
                    Command next = autoFetchRoutine();
                    robot.activeAutoCommand = next;
                    next.schedule();
                }
            });

            Command gapExitCommand = instant(() -> {});
            if (exitPose != null) {
                Path exitPath = Paths.line(currentPose, exitPose)
                    .constant(currentPose.heading())
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
                gapExitCommand = withStallGuard(
                    follow(this.follower, exitPath),
                    "Aborted: Stalled while exiting support gap"
                );
            }

            Command safeTransitCommand;
            if (safeTransitPath == null) {
                double distToStage = Math.hypot(approach.stagePose.x() - transitStart.x(), approach.stagePose.y() - transitStart.y());
                if (distToStage > 0.5) {
                    lastError = String.format(java.util.Locale.US, "autoFetch: No safe transit path returned (dist=%.1f in)", distToStage);
                    return instant(this::cancelFetching);
                }
                safeTransitCommand = instant(() -> {});
            } else {
                safeTransitCommand = withStallGuard(
                    follow(this.follower, safeTransitPath),
                    "Aborted: Stalled during safe transit"
                );
            }

            Pose mainEndPose = approach.needsSweep ? approach.creepPose : (approach.needsCreep ? approach.creepPose : approach.stagePose);
            double biteX = mainEndPose.x() + 1.5 * Math.cos(mainEndPose.heading());
            double biteY = mainEndPose.y() + 1.5 * Math.sin(mainEndPose.heading());

            double[] safeBite = computeSafeCreep(mainEndPose.x(), mainEndPose.y(), biteX, biteY, mainEndPose.heading());
            Pose finalBitePose = new Pose(safeBite[0], safeBite[1], mainEndPose.heading());

            Command finalBiteCommand = instant(() -> {});
            if (Math.hypot(safeBite[0] - mainEndPose.x(), safeBite[1] - mainEndPose.y()) > 0.1) {
                Path finalBitePath = Paths.line(mainEndPose, finalBitePose)
                    .constant(approach.stagePose.heading())
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.2));

                finalBiteCommand = follow(this.follower, finalBitePath);
            }

            if (approach.needsSweep) {
                Path sweepInPath = Paths.curve(approach.stagePose, approach.controlPose, approach.sweepPose)
                    .constant(approach.stagePose.heading())
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.45));

                Path finalCreepPath = Paths.line(approach.sweepPose, approach.creepPose)
                    .constant(approach.stagePose.heading())
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.3));

                Path backOutPath = Paths.path(
                    Paths.line(approach.creepPose, approach.sweepPose),
                    Paths.curve(approach.sweepPose, approach.controlPose, approach.stagePose)
                ).constant(approach.stagePose.heading());

                activeCreepInPath = sweepInPath;
                activeBackOutPath = backOutPath;

                Command sweepCommand = withStallGuard(follow(this.follower, sweepInPath), "Aborted: Stalled during wall sweep");
                Command creepCommand = withStallGuard(follow(this.follower, finalCreepPath), "Aborted: Stalled while intaking flush ball");
                Command backOutCommand = withStallGuard(follow(this.follower, backOutPath), "Aborted: Stalled while backing out");

                return Groups.sequential(
                        instant(() -> robot.intake.spinner.setSpinnerSpinIn()),
                        gapExitCommand,
                        safeTransitCommand,
                        sweepCommand,
                        creepCommand,
                        Groups.race(
                            waitUntil(() -> {
                                if (robot.intake.spinner.sensorDetectsNewBall() || robot.intake.spinner.isSensor1Broken()) {
                                    captured[0] = true;
                                }
                                return captured[0];
                            }),
                            Groups.sequential(
                                waitMs(150),
                                finalBiteCommand,
                                waitMs(INTAKE_TIMEOUT_MS)
                            )
                        ),
                        instant(() -> robot.intake.spinner.setSpinnerSpinZero()),
                        backOutCommand,
                        finishAndLoop
                );
            } else if (approach.needsCreep) {
                Path creepInPath = Paths.line(approach.stagePose, approach.creepPose)
                    .constant(approach.stagePose.heading())
                    .with(Constants.foresightConfig.maxPathSpeed.at(0.4));

                Path backOutPath = Paths.line(approach.creepPose, approach.stagePose)
                    .constant(approach.stagePose.heading());

                activeCreepInPath = creepInPath;
                activeBackOutPath = backOutPath;

                Command creepInCommand = withStallGuard(follow(this.follower, creepInPath), "Aborted: Stalled during wall creep");
                Command backOutCommand = withStallGuard(follow(this.follower, backOutPath), "Aborted: Stalled while backing out");

                return Groups.sequential(
                    instant(() -> robot.intake.spinner.setSpinnerSpinIn()),
                    gapExitCommand,
                    safeTransitCommand,
                    creepInCommand,
                    Groups.race(
                        waitUntil(() -> {
                            if (robot.intake.spinner.sensorDetectsNewBall() || robot.intake.spinner.isSensor1Broken()) {
                                captured[0] = true;
                            }
                            return captured[0];
                        }),
                        Groups.sequential(
                            waitMs(150),
                            finalBiteCommand,
                            waitMs(INTAKE_TIMEOUT_MS)
                        )
                    ),
                    instant(() -> robot.intake.spinner.setSpinnerSpinZero()),
                    backOutCommand,
                    finishAndLoop
                );
            }

            return Groups.sequential(
                instant(() -> robot.intake.spinner.setSpinnerSpinIn()),
                gapExitCommand,
                safeTransitCommand,
                Groups.race(
                    waitUntil(() -> {
                        if (robot.intake.spinner.sensorDetectsNewBall()) captured[0] = true;
                        return captured[0];
                    }),
                    Groups.sequential(
                        waitMs(150),
                        finalBiteCommand,
                        waitMs(INTAKE_TIMEOUT_MS)
                    )
                ),
                finishAndLoop
            );
        } catch (Exception e) {
            lastError = "autoFetch: " + e.getMessage();
            return instant(this::cancelFetching);
        }
    }

    public void cancelFetching() {
        isAutoFetching = false;
        if (robot.activeAutoCommand != null) {
            Scheduler.cancel(robot.activeAutoCommand);
            robot.activeAutoCommand = null;
        }
        robot.intake.spinner.setSpinnerSpinZero();

        this.follower.stop();
        this.follower.drivetrain.stop();
        this.follower.manual();

        activePlan = null;
        activeBall = null;
        activeSafePaths.clear();
        activeCreepInPath = null;
        activeBackOutPath = null;
        activeWeaverDebug = "";
        lastPathStatus = "CANCELLED";
    }

    private Command withStallGuard(Command driveCommand, String errorMessage) {
        long[] lastMoveTime = {0};
        Pose[] lastPose = {null};

        Command stallMonitor = waitUntil(() -> {
            Pose current = this.follower.pose();
            if (lastPose[0] == null) {
                lastPose[0] = current;
                lastMoveTime[0] = System.currentTimeMillis();
                return false;
            }

            double dist = Math.hypot(current.x() - lastPose[0].x(), current.y() - lastPose[0].y());
            if (dist > 0.5) {
                lastPose[0] = current;
                lastMoveTime[0] = System.currentTimeMillis();
            }

            return (System.currentTimeMillis() - lastMoveTime[0]) > 2000;
        });

        return Groups.race(
            driveCommand,
            Groups.sequential(
                stallMonitor,
                instant(() -> {
                    lastError = errorMessage;
                    if (activeBall != null) trackedBalls.remove(activeBall);
                    cancelFetching();
                })
            )
        );
    }

    private int getRemainingCapacity() {
        if (robot.intake.spinner.isFull()) return 0;
        int current = isAutoFetching ? fetchedCount : robot.intake.spinner.getBallCount();
        return Math.max(0, activeFetchLimit - current);
    }


    // =========================================================================
    // 8. APPROACH PLANNING MATH
    // =========================================================================

    private ApproachPlan buildApproachPlan(Pose from, DetectedBall targetBall) {
        return buildApproachPlan(
                from,
                targetBall.getGlobalX(),
                targetBall.getGlobalY(),
                targetBall.vx,
                targetBall.vy
        );
    }

    private ApproachPlan buildApproachPlan(Pose from, double ballX, double ballY, double ballVx, double ballVy) {
        if (!Double.isFinite(ballX) || !Double.isFinite(ballY)) {
            System.out.printf(java.util.Locale.US, "CULLED nan: ball=(%.1f,%.1f)%n", ballX, ballY);
            return new ApproachPlan(from, from, false, false);
        }

        double initialDx = ballX - from.x();
        double initialDy = ballY - from.y();
        double predictionTime = Math.min(Math.hypot(initialDx, initialDy) / ROBOT_AVG_SPEED_IPS, 1.5);

        double MAX_VALID_BALL_SPEED_IPS = 20.0;
        double predVx = Double.isFinite(ballVx) ? ballVx : 0.0;
        double predVy = Double.isFinite(ballVy) ? ballVy : 0.0;
        if (Math.hypot(predVx, predVy) > MAX_VALID_BALL_SPEED_IPS) {
            predVx = 0.0;
            predVy = 0.0;
        }

        double px = clamp(ballX + (predVx * predictionTime), BALL_RADIUS_INCHES, FIELD_SIZE_INCHES - BALL_RADIUS_INCHES);
        double py = clamp(ballY + (predVy * predictionTime), BALL_RADIUS_INCHES, FIELD_SIZE_INCHES - BALL_RADIUS_INCHES);

        // Midfield gap logic for narrow transit fetches
        if (midfieldObstacleEnabled) {
            ApproachPlan corridorPlan = tryBuildMidfieldCorridorPlan(from, px, py);
            if (corridorPlan != null) {
                return corridorPlan;
            }
        }

        double dx = px - from.x();
        double dy = py - from.y();
        double dist = Math.hypot(dx, dy);

        double distToXWall = Math.min(px, FIELD_SIZE_INCHES - px);
        double distToYWall = Math.min(py, FIELD_SIZE_INCHES - py);
        boolean nearWall = distToXWall < 15.0 || distToYWall < 15.0;

        double ux, uy;
        if (nearWall) {
            if (distToXWall < distToYWall) {
                ux = (px < FIELD_SIZE_INCHES / 2.0) ? -1.0 : 1.0;
                uy = 0.0;
            } else {
                ux = 0.0;
                uy = (py < FIELD_SIZE_INCHES / 2.0) ? -1.0 : 1.0;
            }
        } else {
            ux = (dist < 1e-3) ? Math.cos(from.heading() - INTAKE_HEADING_OFFSET_RAD) : dx / dist;
            uy = (dist < 1e-3) ? Math.sin(from.heading() - INTAKE_HEADING_OFFSET_RAD) : dy / dist;
        }

        double rawNaiveX = px - INTAKE_STANDOFF_INCHES * ux;
        double rawNaiveY = py - INTAKE_STANDOFF_INCHES * uy;
        double[] naiveCoords = clampToSafeStageArea(rawNaiveX, rawNaiveY, false);
        double naiveX = naiveCoords[0];
        double naiveY = naiveCoords[1];
        boolean naiveWasClamped = Math.hypot(naiveX - rawNaiveX, naiveY - rawNaiveY) > 1e-3;

        PoleRect conflict = findConflictPole(px, py, naiveX, naiveY);

        if (conflict == null) {
            boolean nearCornerOrFlower = isNearCornerOrFlower(px, py, BEZIER_TRIGGER_DISTANCE_INCHES);

            if (nearWall && naiveWasClamped && nearCornerOrFlower) {
                java.util.List<Boolean> wallOrder = new java.util.ArrayList<>();
                if (distToXWall < 15.0 && distToYWall < 15.0) {
                    if (distToXWall <= distToYWall) {
                        wallOrder.add(true);
                        wallOrder.add(false);
                    } else {
                        wallOrder.add(false);
                        wallOrder.add(true);
                    }
                } else {
                    wallOrder.add(distToXWall < 15.0);
                }

                for (boolean alongXWall : wallOrder) {
                    double preferredDir = alongXWall
                        ? ((from.y() < py) ? 1.0 : -1.0)
                        : ((from.x() < px) ? 1.0 : -1.0);

                    StringBuilder log = new StringBuilder();
                    for (double flushLead : new double[]{4.0, 2.0}) {
                        for (double dir : new double[]{preferredDir, -preferredDir}) {
                            for (double pullBack : new double[]{12.0, 9.0, 6.0}) {
                                String[] reject = {null};
                                ApproachPlan sweepPlan = tryBuildWallSweep(
                                    alongXWall, dir, px, py,
                                    ROBOT_HALF_LENGTH_INCHES, ROBOT_HALF_WIDTH_INCHES,
                                    pullBack, flushLead, reject);
                                if (sweepPlan != null) {
                                    lastSweepDebug = String.format(java.util.Locale.US,
                                        "OK axis=%s dir=%.0f pull=%.1f lead=%.1f",
                                        alongXWall ? "X" : "Y", dir, pullBack, flushLead);
                                    return sweepPlan;
                                }
                                if (reject[0] != null) {
                                    log.append(String.format(java.util.Locale.US,
                                        "[d=%.0f,p=%.0f,l=%.0f:%s] ", dir, pullBack, flushLead, reject[0]));
                                }
                            }
                        }
                    }
                    lastSweepDebug = String.format(java.util.Locale.US,
                        "FAIL axis=%s ball=(%.1f,%.1f) %s",
                        alongXWall ? "X" : "Y", px, py, log);
                }
            }

            double heading = Math.atan2(uy, ux) + INTAKE_HEADING_OFFSET_RAD;
            double wallCreepDistance = nearWall ? 4.0 : 0.0;
            double targetStandoff = INTAKE_STANDOFF_INCHES;

            // NEW: Intentional lateral shift and deeper creep for specific midfield flowers
            boolean avoidFlower = false;
            double pushDirX = 0.0;
            double pushDirY = 0.0;

            // Only apply this specialized detour when the midfield barrier is active
            if (nearWall && midfieldObstacleEnabled) {
                for (StaticObstacleZone flower : FLOWERS) {
                    double cx = (flower.physMinX + flower.physMaxX) / 2.0;
                    double cy = (flower.physMinY + flower.physMaxY) / 2.0;

                    // Identify the Top flower on the Red side (x ~ 46.75, y ~ 141.5)
                    boolean isRedTopFlower = (alliance == Alliance.RED && cx < MIDFIELD_X_INCHES && cy > MIDFIELD_X_INCHES);

                    // Identify the Bottom flower on the Blue side (x ~ 94.75, y ~ 0.0)
                    boolean isBlueBottomFlower = (alliance == Alliance.BLUE && cx > MIDFIELD_X_INCHES && cy < MIDFIELD_X_INCHES);

                    if ((isRedTopFlower || isBlueBottomFlower) && Math.hypot(px - cx, py - cy) < 18.0) {
                        avoidFlower = true;
                        targetStandoff = INTAKE_STANDOFF_INCHES - 2.5; // Drive 2.5 inches deeper
                        wallCreepDistance = 8.0; // Start the blue creep line further back

                        if (Math.abs(uy) > Math.abs(ux)) {
                            pushDirX = (px > cx) ? 1.0 : -1.0; // Shift left/right away from flower
                        } else {
                            pushDirY = (py > cy) ? 1.0 : -1.0; // Shift up/down away from flower
                        }
                        break;
                    }
                }
            }

            double activeStandoff = targetStandoff + wallCreepDistance;

            double fieldMin = WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES;
            double fieldMax = FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES - ZONE_MARGIN_INCHES;

            double halfExtentX = (Math.abs(ux) > Math.abs(uy)) ? ROBOT_FRONT_TO_CENTER_INCHES : ROBOT_HALF_WIDTH_INCHES;
            double halfExtentY = (Math.abs(ux) > Math.abs(uy)) ? ROBOT_HALF_WIDTH_INCHES : ROBOT_FRONT_TO_CENTER_INCHES;
            double wallMinX = halfExtentX + WALL_CREEP_SAFETY_INCHES;
            double wallMaxX = FIELD_SIZE_INCHES - halfExtentX - WALL_CREEP_SAFETY_INCHES;
            double wallMinY = halfExtentY + WALL_CREEP_SAFETY_INCHES;
            double wallMaxY = FIELD_SIZE_INCHES - halfExtentY - WALL_CREEP_SAFETY_INCHES;

            double bestShift = 0.0;
            double bestStageX = rawNaiveX;
            double bestStageY = rawNaiveY;
            double maxShift = ROBOT_HALF_WIDTH_INCHES - 0.5;
            boolean foundClear = false;

            double perpX = -uy;
            double perpY = ux;

            // Build the sequence of shifts to test, prioritizing the flower avoidance shift
            java.util.List<Double> shiftSequence = new java.util.ArrayList<>();
            if (avoidFlower) {
                double idealSign = 1.0;
                if (pushDirX != 0) {
                    idealSign = Math.signum(pushDirX) == Math.signum(perpX) ? 1.0 : -1.0;
                } else if (pushDirY != 0) {
                    idealSign = Math.signum(pushDirY) == Math.signum(perpY) ? 1.0 : -1.0;
                }
                // Test the intentional offsets first so they lock in before the straight-on approach
                shiftSequence.add(4.0 * idealSign);
                shiftSequence.add(4.5 * idealSign);
                shiftSequence.add(5.0 * idealSign);
                shiftSequence.add(3.5 * idealSign);
            }

            // Append standard search pattern
            for (double s = 0.0; s <= maxShift; s += 0.25) {
                shiftSequence.add(s);
                if (s != 0.0) shiftSequence.add(-s);
            }

            for (double shift : shiftSequence) {
                double testPx = px + shift * perpX;
                double testPy = py + shift * perpY;

                double unclampedTestStageX = testPx - activeStandoff * ux;
                double unclampedTestStageY = testPy - activeStandoff * uy;
                double testStageX = clamp(unclampedTestStageX, fieldMin, fieldMax);
                double testStageY = clamp(unclampedTestStageY, fieldMin, fieldMax);

                if (Math.hypot(testStageX - unclampedTestStageX, testStageY - unclampedTestStageY) > 1e-3) continue;
                if (isStagePoseNotOutsideAllObstacles(testStageX, testStageY)) continue;

                double testProj = (testPx - testStageX) * ux + (testPy - testStageY) * uy;
                double testNeeded = Math.max(0.0, testProj - targetStandoff);

                double desiredCreepX = testStageX + testNeeded * ux;
                double desiredCreepY = testStageY + testNeeded * uy;

                if (nearWall) {
                    desiredCreepX = clamp(desiredCreepX, wallMinX, wallMaxX);
                    desiredCreepY = clamp(desiredCreepY, wallMinY, wallMaxY);
                }

                double[] creepEnd = computeSafeCreep(testStageX, testStageY, desiredCreepX, desiredCreepY, heading);
                if (Math.hypot(creepEnd[0] - desiredCreepX, creepEnd[1] - desiredCreepY) < 0.1) {
                    bestShift = shift;
                    bestStageX = testStageX;
                    bestStageY = testStageY;
                    foundClear = true;
                    break;
                }
            }

            if (!foundClear) {
                double[] fallbackClamp = clampToSafeStageArea(px - activeStandoff * ux, py - activeStandoff * uy, false);
                bestStageX = fallbackClamp[0];
                bestStageY = fallbackClamp[1];

                if (isStagePoseNotOutsideAllObstacles(bestStageX, bestStageY)) {
                    Pose fallback = new Pose(bestStageX, bestStageY, from.heading());
                    return new ApproachPlan(fallback, fallback, false, false);
                }
            }

            Pose stagePose = new Pose(bestStageX, bestStageY, heading);
            double targetX = px + bestShift * perpX;
            double targetY = py + bestShift * perpY;

            double projectedDist = (targetX - bestStageX) * ux + (targetY - bestStageY) * uy;

            // Apply the new deeper standoff target to the final plan
            double neededCreep = Math.max(0.0, projectedDist - targetStandoff);

            if (neededCreep > MIN_CREEP_INCHES) {
                double rawCreepX = bestStageX + neededCreep * ux;
                double rawCreepY = bestStageY + neededCreep * uy;

                double[] creepCoords = computeSafeCreep(bestStageX, bestStageY, rawCreepX, rawCreepY, heading);
                if (Math.hypot(creepCoords[0] - bestStageX, creepCoords[1] - bestStageY) > MIN_CREEP_INCHES) {
                    Pose creepPose = new Pose(creepCoords[0], creepCoords[1], heading);
                    return new ApproachPlan(stagePose, creepPose, true, true);
                }
            }
            return new ApproachPlan(stagePose, stagePose, false, true);
        }

        double centerY = (conflict.physMinY + conflict.physMaxY) / 2.0;

        double leftX   = Math.min(px - INTAKE_STANDOFF_INCHES, conflict.mathMinX - ZONE_MARGIN_INCHES);
        double rightX  = Math.max(px + INTAKE_STANDOFF_INCHES, conflict.mathMaxX + ZONE_MARGIN_INCHES);
        double bottomY = Math.min(py - INTAKE_STANDOFF_INCHES, conflict.mathMinY - ZONE_MARGIN_INCHES);
        double topY    = Math.max(py + INTAKE_STANDOFF_INCHES, conflict.mathMaxY + ZONE_MARGIN_INCHES);

        double[][] candidates = {
                {leftX, py, 1.0, 0.0,  (px <= conflict.centerX) ? 1.0 : 0.0},
                {rightX, py, -1.0, 0.0, (px >= conflict.centerX) ? 1.0 : 0.0},
                {px, bottomY, 0.0, 1.0, (py <= centerY) ? 1.0 : 0.0},
                {px, topY, 0.0, -1.0,  (py >= centerY) ? 1.0 : 0.0}
        };

        double bestDist = Double.MAX_VALUE;
        double stageX = px;
        double stageY = py;
        double creepDirX = 0.0;
        double creepDirY = 0.0;

        for (double[] cand : candidates) {
            if (cand[4] == 1.0) {
                double cx = clamp(cand[0], WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES, FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES - ZONE_MARGIN_INCHES);
                double cy = clamp(cand[1], WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES, FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES - ZONE_MARGIN_INCHES);

                boolean clipsOther = false;
                if (conflict == RED_POLE_RECT && BLUE_POLE_RECT.containsInZone(cx, cy)) clipsOther = true;
                if (conflict == BLUE_POLE_RECT && RED_POLE_RECT.containsInZone(cx, cy)) clipsOther = true;

                if (!clipsOther) {
                    double d = Math.hypot(cx - naiveX, cy - naiveY);
                    if (d < bestDist) {
                        bestDist = d;
                        stageX = cx;
                        stageY = cy;
                        creepDirX = cand[2];
                        creepDirY = cand[3];
                    }
                }
            }
        }

        double[] stageCoords = clampToSafeStageArea(stageX, stageY, true);
        stageX = stageCoords[0];
        stageY = stageCoords[1];

        double heading = Math.atan2(creepDirY, creepDirX) + INTAKE_HEADING_OFFSET_RAD;

        double fieldMin = WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES;
        double fieldMax = FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES - ZONE_MARGIN_INCHES;

        double halfExtentX = (creepDirX != 0.0) ? ROBOT_FRONT_TO_CENTER_INCHES : ROBOT_HALF_WIDTH_INCHES;
        double halfExtentY = (creepDirX != 0.0) ? ROBOT_HALF_WIDTH_INCHES : ROBOT_FRONT_TO_CENTER_INCHES;
        double wallMinX = halfExtentX + WALL_CREEP_SAFETY_INCHES;
        double wallMaxX = FIELD_SIZE_INCHES - halfExtentX - WALL_CREEP_SAFETY_INCHES;
        double wallMinY = halfExtentY + WALL_CREEP_SAFETY_INCHES;
        double wallMaxY = FIELD_SIZE_INCHES - halfExtentY - WALL_CREEP_SAFETY_INCHES;

        double bestShift = 0.0;
        double bestStageX = stageX;
        double bestStageY = stageY;
        double maxShift = ROBOT_HALF_WIDTH_INCHES - 0.5;
        boolean foundClear = false;

        double perpX = -creepDirY;
        double perpY = creepDirX;

        for (double s = 0.0; s <= maxShift; s += 0.25) {
            for (double sign : new double[]{1.0, -1.0}) {
                if (s == 0.0 && sign == -1.0) continue;

                double shift = s * sign;
                double testPx = px + shift * perpX;
                double testPy = py + shift * perpY;

                double unclampedTestStageX = stageX + shift * perpX;
                double unclampedTestStageY = stageY + shift * perpY;
                double testStageX = clamp(unclampedTestStageX, fieldMin, fieldMax);
                double testStageY = clamp(unclampedTestStageY, fieldMin, fieldMax);

                if (Math.hypot(testStageX - unclampedTestStageX, testStageY - unclampedTestStageY) > 1e-3) continue;
                if (isStagePoseNotOutsideAllObstacles(testStageX, testStageY)) continue;

                double testProj = (testPx - testStageX) * creepDirX + (testPy - testStageY) * creepDirY;
                double testNeeded = Math.max(0.0, testProj - INTAKE_STANDOFF_INCHES);

                double desiredCreepX = testStageX + testNeeded * creepDirX;
                double desiredCreepY = testStageY + testNeeded * creepDirY;

                double[] creepEnd = computeSafeCreep(testStageX, testStageY, desiredCreepX, desiredCreepY, heading);
                if (Math.hypot(creepEnd[0] - desiredCreepX, creepEnd[1] - desiredCreepY) < 0.1) {
                    bestShift = shift;
                    bestStageX = testStageX;
                    bestStageY = testStageY;
                    foundClear = true;
                    break;
                }
            }
            if (foundClear) break;
        }

        if (!foundClear) {
            bestStageX = stageX;
            bestStageY = stageY;

            if (isStagePoseNotOutsideAllObstacles(bestStageX, bestStageY)) {
                System.out.printf(java.util.Locale.US,
                    "CULLED pole: ball=(%.1f,%.1f) stage=(%.1f,%.1f) r=%.2f%n",
                    px, py, bestStageX, bestStageY, ROBOT_CORNER_RADIUS_INCHES);
                Pose fallback = new Pose(bestStageX, bestStageY, from.heading());
                return new ApproachPlan(fallback, fallback, false, false);
            }
        }

        Pose finalStagePose = new Pose(bestStageX, bestStageY, heading);
        double targetX = px + bestShift * perpX;
        double targetY = py + bestShift * perpY;

        double projectedDist = (targetX - bestStageX) * creepDirX + (targetY - bestStageY) * creepDirY;
        double neededCreep = Math.max(0.0, projectedDist - INTAKE_STANDOFF_INCHES);

        if (neededCreep > MIN_CREEP_INCHES) {
            double rawCreepX = bestStageX + neededCreep * creepDirX;
            double rawCreepY = bestStageY + neededCreep * creepDirY;

            double[] creepCoords = computeSafeCreep(bestStageX, bestStageY, rawCreepX, rawCreepY, heading);
            if (Math.hypot(creepCoords[0] - bestStageX, creepCoords[1] - bestStageY) > MIN_CREEP_INCHES) {
                Pose creepPose = new Pose(creepCoords[0], creepCoords[1], heading);
                return new ApproachPlan(finalStagePose, creepPose, true, true);
            }
        }
        return new ApproachPlan(finalStagePose, finalStagePose, false, true);
    }

    private ApproachPlan tryBuildWallSweep(
            boolean sweepAlongXWall,
            double sweepDir,
            double px,
            double py,
            double halfLength,
            double halfWidth,
            double pullBack,
            double flushLead,
            String[] rejectReason) {

        double sweepAngle;
        double flushX, flushY, rawCreepX, rawCreepY, stageX, stageY, controlX, controlY;
        double minWallStage = WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES;

        if (sweepAlongXWall) {
            boolean isLeftWall = px < FIELD_SIZE_INCHES / 2.0;
            sweepAngle = (sweepDir > 0 ? Math.PI / 2.0 : -Math.PI / 2.0);

            flushX = isLeftWall
                ? (halfWidth + WALL_CREEP_SAFETY_INCHES)
                : (FIELD_SIZE_INCHES - halfWidth - WALL_CREEP_SAFETY_INCHES);
            flushY = py - sweepDir * (ROBOT_FRONT_TO_CENTER_INCHES + flushLead);

            rawCreepX = flushX;
            rawCreepY = py - sweepDir * (ROBOT_FRONT_TO_CENTER_INCHES - 2.0);

            stageX = isLeftWall
                ? Math.max(flushX + pullBack, minWallStage)
                : Math.min(flushX - pullBack, FIELD_SIZE_INCHES - minWallStage);
            stageY = flushY - sweepDir * pullBack;

            controlX = flushX;
            controlY = stageY;
        } else {
            boolean isBottomWall = py < FIELD_SIZE_INCHES / 2.0;
            sweepAngle = (sweepDir > 0 ? 0.0 : Math.PI);

            flushY = isBottomWall
                ? (halfWidth + WALL_CREEP_SAFETY_INCHES)
                : (FIELD_SIZE_INCHES - halfWidth - WALL_CREEP_SAFETY_INCHES);
            flushX = px - sweepDir * (ROBOT_FRONT_TO_CENTER_INCHES + flushLead);

            rawCreepY = flushY;
            rawCreepX = px - sweepDir * (ROBOT_FRONT_TO_CENTER_INCHES - 2.0);

            stageY = isBottomWall
                ? Math.max(flushY + pullBack, minWallStage)
                : Math.min(flushY - pullBack, FIELD_SIZE_INCHES - minWallStage);
            stageX = flushX - sweepDir * pullBack;

            controlX = stageX;
            controlY = flushY;
        }

        double sweepHeading = sweepAngle + INTAKE_HEADING_OFFSET_RAD;

        if (isStagePoseNotOutsideAllObstacles(stageX, stageY)) {
            if (rejectReason != null) {
                rejectReason[0] = String.format(java.util.Locale.US, "STAGE(%.1f,%.1f)", stageX, stageY);
            }
            return null;
        }

        double cosH = Math.abs(Math.cos(sweepAngle));
        double sinH = Math.abs(Math.sin(sweepAngle));
        double halfExtentX = halfLength * cosH + halfWidth * sinH;
        double halfExtentY = halfLength * sinH + halfWidth * cosH;

        if (!isRobotBoxClear(flushX, flushY, halfExtentX, halfExtentY)) {
            if (rejectReason != null) {
                rejectReason[0] = String.format(java.util.Locale.US, "FLUSH(%.1f,%.1f)", flushX, flushY);
            }
            return null;
        }

        double[] safeCreep = computeSafeCreep(flushX, flushY, rawCreepX, rawCreepY, sweepAngle);
        if (Math.hypot(safeCreep[0] - flushX, safeCreep[1] - flushY) <= MIN_CREEP_INCHES) {
            if (rejectReason != null) {
                rejectReason[0] = String.format(java.util.Locale.US, "CREEP_SHORT(%.1f,%.1f)", safeCreep[0], safeCreep[1]);
            }
            return null;
        }
        if (Math.hypot(safeCreep[0] - rawCreepX, safeCreep[1] - rawCreepY) > 3.0) {
            if (rejectReason != null) {
                rejectReason[0] = String.format(java.util.Locale.US, "CREEP_CUT(%.1f,%.1f vs %.1f,%.1f)",
                        safeCreep[0], safeCreep[1], rawCreepX, rawCreepY);
            }
            return null;
        }

        int curveSamples = 24;
        for (int i = 0; i <= curveSamples; i++) {
            double t = (double) i / curveSamples;
            double u = 1.0 - t;
            double bx = u * u * stageX + 2.0 * u * t * controlX + t * t * flushX;
            double by = u * u * stageY + 2.0 * u * t * controlY + t * t * flushY;
            if (!isRobotBoxClear(bx, by, halfExtentX, halfExtentY)) {
                if (rejectReason != null) {
                    rejectReason[0] = String.format(java.util.Locale.US, "CURVE_t=%.2f(%.1f,%.1f)", t, bx, by);
                }
                return null;
            }
        }

        int creepSamples = 8;
        for (int i = 0; i <= creepSamples; i++) {
            double t = (double) i / creepSamples;
            double cx = flushX + t * (safeCreep[0] - flushX);
            double cy = flushY + t * (safeCreep[1] - flushY);
            if (!isRobotBoxClear(cx, cy, halfExtentX, halfExtentY)) {
                if (rejectReason != null) {
                    rejectReason[0] = String.format(java.util.Locale.US, "CREEP_SAMP(%.1f,%.1f)", cx, cy);
                }
                return null;
            }
        }

        Pose stagePose = new Pose(stageX, stageY, sweepHeading);
        Pose controlPose = new Pose(controlX, controlY);
        Pose sweepPose = new Pose(flushX, flushY, sweepHeading);
        Pose creepPose = new Pose(safeCreep[0], safeCreep[1], sweepHeading);

        return new ApproachPlan(stagePose, controlPose, sweepPose, creepPose, true, true, true);
    }

    private ApproachPlan tryBuildMidfieldCorridorPlan(Pose from, double px, double py) {
        if (!midfieldObstacleEnabled) return null;

        boolean ballInGapX = px >= RED_POLE_RECT.physMaxX && px <= BLUE_POLE_RECT.physMinX;
        boolean ballInGapY = py >= (RED_POLE_RECT.physMinY - 15.0) && py <= (RED_POLE_RECT.physMaxY + 15.0);
        boolean ballInGap = ballInGapX && ballInGapY;

        boolean ballOnTape = px >= MIDFIELD_LINES[0].mathMinX && px <= MIDFIELD_LINES[0].mathMaxX;

        if (!ballInGap && !ballOnTape) return null;

        double halfWidth = ROBOT_HALF_WIDTH_INCHES;
        double halfLength = ROBOT_HALF_LENGTH_INCHES;
        double sideSafety = Math.max(Math.max(STRAIGHT_POLE_SAFETY_INCHES, MIDFIELD_LINE_SAFETY_INCHES), 0.5);
        double fieldMin = WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES;
        double fieldMax = FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES - ZONE_MARGIN_INCHES;

        boolean ballOnLeft = px < MIDFIELD_X_INCHES;

        double redLaneMinX = RED_POLE_RECT.physMaxX + halfWidth + sideSafety;
        double redLaneMaxX = MIDFIELD_LINES[0].physMinX - halfWidth - sideSafety;
        double blueLaneMinX = MIDFIELD_LINES[0].physMaxX + halfWidth + sideSafety;
        double blueLaneMaxX = BLUE_POLE_RECT.physMinX - halfWidth - sideSafety;

        double safeLaneMinX = ballOnLeft ? redLaneMinX : blueLaneMinX;
        double safeLaneMaxX = ballOnLeft ? redLaneMaxX : blueLaneMaxX;

        double corridorX = clamp(px, safeLaneMinX, safeLaneMaxX);

        boolean robotInsideMiddleX = from.x() >= RED_POLE_RECT.physMaxX - ZONE_MARGIN_INCHES &&
                from.x() <= BLUE_POLE_RECT.physMinX + ZONE_MARGIN_INCHES;
        boolean robotInsideMiddleY = from.y() >= RED_POLE_RECT.physMinY - 15.0 &&
                from.y() <= RED_POLE_RECT.physMaxY + 15.0;
        boolean robotInsideMiddle = robotInsideMiddleX && robotInsideMiddleY;

        boolean ballInOrangeZone = ballOnLeft ? (px > safeLaneMaxX) : (px < safeLaneMinX);

        double stageX;
        if (ballInOrangeZone) {
            double edgeStageX = ballOnLeft
                    ? (MIDFIELD_LINES[0].mathMinX - ZONE_MARGIN_INCHES)
                    : (MIDFIELD_LINES[0].mathMaxX + ZONE_MARGIN_INCHES);
            stageX = clamp(edgeStageX, fieldMin, fieldMax);
        } else {
            stageX = corridorX;
        }

        double preferredDir = (from.y() < py) ? 1.0 : -1.0;
        double strictMathMinY = RED_POLE_RECT.mathMinY;
        double strictMathMaxY = RED_POLE_RECT.mathMaxY;

        for (double dirY : new double[]{preferredDir, -preferredDir}) {
            double sweepAngle = (dirY > 0) ? (Math.PI / 2.0) : (-Math.PI / 2.0);
            double heading = sweepAngle + INTAKE_HEADING_OFFSET_RAD;
            double rawCreepY = py - dirY * INTAKE_STANDOFF_INCHES;

            if (robotInsideMiddle) {
                if (dirY * (rawCreepY - from.y()) < 0.0) continue;

                double[] safeCreep = computeSafeCreep(from.x(), from.y(), from.x(), rawCreepY, sweepAngle);
                Pose stagePose = new Pose(from.x(), from.y(), heading);
                Pose creepPose = new Pose(from.x(), safeCreep[1], heading);

                boolean needsCreep = Math.hypot(creepPose.x() - stagePose.x(), creepPose.y() - stagePose.y()) > MIN_CREEP_INCHES;
                return new ApproachPlan(stagePose, needsCreep ? creepPose : stagePose, needsCreep, true);
            }

            double stageY;
            if (ballInGapY) {
                double requiredStageY = (dirY > 0) ? (strictMathMinY - ZONE_MARGIN_INCHES) : (strictMathMaxY + ZONE_MARGIN_INCHES);
                stageY = clamp(requiredStageY, fieldMin, fieldMax);

                if (dirY * (rawCreepY - stageY) < 0.0) {
                    stageY = clamp(rawCreepY - dirY * 15.0, fieldMin, fieldMax);
                }
            } else {
                stageY = clamp(rawCreepY - dirY * 15.0, fieldMin, fieldMax);
                if (isStagePoseNotOutsideAllObstacles(stageX, stageY)) {
                    stageY = clamp(rawCreepY - dirY * 10.0, fieldMin, fieldMax);
                }
            }

            // FIX: Never allow the staging coordinate to fall inside the vertical bounds of the poles.
            // If the pullback drops it in the gap, push it out to the side the robot is coming from.
            if (stageY >= strictMathMinY - ZONE_MARGIN_INCHES && stageY <= strictMathMaxY + ZONE_MARGIN_INCHES) {
                stageY = (from.y() > strictMathMaxY)
                        ? (strictMathMaxY + ZONE_MARGIN_INCHES)
                        : (strictMathMinY - ZONE_MARGIN_INCHES);
                stageY = clamp(stageY, fieldMin, fieldMax);
            }

            if (isStagePoseNotOutsideAllObstacles(stageX, stageY)) {
                double[] fb = clampToSafeStageArea(stageX, stageY, true);
                stageX = fb[0];
                stageY = fb[1];
                if (isStagePoseNotOutsideAllObstacles(stageX, stageY)) continue;
            }

            double slideDist = Math.abs(corridorX - stageX);
            boolean needsSlide = slideDist > 0.1;
            if (needsSlide) {
                boolean slideClear = true;
                int slideSamples = Math.max(4, (int) Math.ceil(slideDist / 0.5));
                for (int i = 0; i <= slideSamples; i++) {
                    double t = (double) i / slideSamples;
                    double sx = stageX + t * (corridorX - stageX);
                    if (!isRobotBoxClear(sx, stageY, halfWidth, halfLength)) {
                        slideClear = false;
                        break;
                    }
                }
                if (!slideClear) continue;
            }

            double[] safeCreep = computeSafeCreep(corridorX, stageY, corridorX, rawCreepY, sweepAngle);
            double actualCreepY = safeCreep[1];

            if (dirY * (actualCreepY - stageY) < -1e-4) continue;
            if (Math.abs(actualCreepY - rawCreepY) > 3.0) continue;

            boolean creepClear = true;
            int creepSamples = Math.max(4, (int) Math.ceil(Math.abs(actualCreepY - stageY) / 2.0));
            for (int i = 0; i <= creepSamples; i++) {
                double t = (double) i / creepSamples;
                double cy = stageY + t * (actualCreepY - stageY);
                if (!isRobotBoxClear(corridorX, cy, halfWidth, halfLength)) {
                    creepClear = false;
                    break;
                }
            }
            if (!creepClear) continue;

            Pose stagePose = new Pose(stageX, stageY, heading);
            Pose creepPose = new Pose(corridorX, actualCreepY, heading);

            if (needsSlide) {
                Pose controlPose = new Pose((stageX + corridorX) / 2.0, stageY);
                Pose alignPose = new Pose(corridorX, stageY, heading);
                return new ApproachPlan(stagePose, controlPose, alignPose, creepPose, true, true, true);
            }

            boolean needsCreep = Math.abs(actualCreepY - stageY) > MIN_CREEP_INCHES;
            return new ApproachPlan(stagePose, needsCreep ? creepPose : stagePose, needsCreep, true);
        }
        return null;
    }


    // =========================================================================
    // 9. LOW-LEVEL GEOMETRY UTILITIES
    // =========================================================================

    private double[] clampToSafeStageArea(double x, double y, boolean includePoles) {
        double fieldMin = WALL_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES;
        double fieldMax = FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES - ZONE_MARGIN_INCHES;
        double flowerClearance = FLOWER_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES;

        double sx = clamp(x, fieldMin, fieldMax);
        double sy = clamp(y, fieldMin, fieldMax);

        int maxPasses = FLOWERS.length
                + (includePoles ? POLES.length : 0)
                + (midfieldObstacleEnabled ? MIDFIELD_LINES.length : 0)
                + 2;

        for (int pass = 0; pass < maxPasses; pass++) {
            boolean changed = false;

            for (StaticObstacleZone flower : FLOWERS) {
                double[] pushed = pushOutOfRect(
                    sx, sy,
                    flower.physMinX - flowerClearance,
                    flower.physMaxX + flowerClearance,
                    flower.physMinY - flowerClearance,
                    flower.physMaxY + flowerClearance,
                    fieldMin, fieldMax
                );
                if (pushed[0] != sx || pushed[1] != sy) {
                    sx = pushed[0];
                    sy = pushed[1];
                    changed = true;
                }
            }

            if (includePoles && midfieldObstacleEnabled) {
                for (PoleRect pole : POLES) {
                    // FIX: Sync clamp boundaries with padded math bounds
                    double pMinX = pole.mathMinX;
                    double pMaxX = pole.mathMaxX;
                    double pMinY = pole.mathMinY;
                    double pMaxY = pole.mathMaxY;

                    if (sx <= pMinX || sx >= pMaxX || sy <= pMinY || sy >= pMaxY) continue;

                    for (StaticObstacleZone line : MIDFIELD_LINES) {
                        double lineClearance = line.clearanceInches + ZONE_MARGIN_INCHES;
                        double lMinX = line.physMinX - lineClearance;
                        double lMaxX = line.physMaxX + lineClearance;
                        double lMinY = line.physMinY - lineClearance;
                        double lMaxY = line.physMaxY + lineClearance;

                        if (sx < lMinX || sx > lMaxX || sy < lMinY || sy > lMaxY) continue;

                        boolean onLeftSide = sx <= (lMinX + lMaxX) / 2.0;
                        double unionX = onLeftSide ? Math.min(pMinX, lMinX) : Math.max(pMaxX, lMaxX);
                        double exitLineX = onLeftSide ? lMinX : lMaxX;

                        double bestDist = Double.MAX_VALUE;
                        double bestX = sx;
                        double bestY = sy;

                        if (unionX >= fieldMin && unionX <= fieldMax) {
                            double d = Math.abs(sx - unionX);
                            if (d < bestDist) { bestDist = d; bestX = unionX; bestY = sy; }
                        }
                        if (exitLineX >= fieldMin && exitLineX <= fieldMax) {
                            if (pMinY >= fieldMin) {
                                double d = Math.hypot(exitLineX - sx, sy - pMinY);
                                if (d < bestDist) { bestDist = d; bestX = exitLineX; bestY = pMinY; }
                            }
                            if (pMaxY <= fieldMax) {
                                double d = Math.hypot(exitLineX - sx, pMaxY - sy);
                                if (d < bestDist) { bestDist = d; bestX = exitLineX; bestY = pMaxY; }
                            }
                        }

                        if (bestX != sx || bestY != sy) {
                            sx = bestX;
                            sy = bestY;
                            changed = true;
                        }
                    }
                }
            }

            if (midfieldObstacleEnabled) {
                for (StaticObstacleZone line : MIDFIELD_LINES) {
                    double lineClearance = line.clearanceInches + ZONE_MARGIN_INCHES;
                    double[] pushed = pushOutOfRect(
                        sx, sy,
                        line.physMinX - lineClearance,
                        line.physMaxX + lineClearance,
                        line.physMinY - lineClearance,
                        line.physMaxY + lineClearance,
                        fieldMin, fieldMax
                    );
                    if (pushed[0] != sx || pushed[1] != sy) {
                        sx = pushed[0];
                        sy = pushed[1];
                        changed = true;
                    }
                }
            }

            if (includePoles) {
                for (PoleRect pole : POLES) {
                    // FIX: Sync clamp boundaries with padded math bounds
                    double[] pushed = pushOutOfRect(
                        sx, sy,
                        pole.mathMinX,
                        pole.mathMaxX,
                        pole.mathMinY,
                        pole.mathMaxY,
                        fieldMin, fieldMax
                    );
                    if (pushed[0] != sx || pushed[1] != sy) {
                        sx = pushed[0];
                        sy = pushed[1];
                        changed = true;
                    }
                }
            }

            double cx = clamp(sx, fieldMin, fieldMax);
            double cy = clamp(sy, fieldMin, fieldMax);
            if (cx != sx || cy != sy) {
                sx = cx;
                sy = cy;
                changed = true;
            }

            if (!changed) break;
        }

        return new double[]{sx, sy};
    }

    private static double[] pushOutOfRect(double x, double y,
                                          double minX, double maxX, double minY, double maxY,
                                          double fieldMin, double fieldMax) {
        if (x <= minX || x >= maxX || y <= minY || y >= maxY) {
            return new double[]{x, y};
        }

        double bestDist = Double.MAX_VALUE;
        double bestX = x;
        double bestY = y;

        if (minX >= fieldMin) {
            double d = x - minX;
            if (d < bestDist) { bestDist = d; bestX = minX; bestY = y; }
        }
        if (maxX <= fieldMax) {
            double d = maxX - x;
            if (d < bestDist) { bestDist = d; bestX = maxX; bestY = y; }
        }
        if (minY >= fieldMin) {
            double d = y - minY;
            if (d < bestDist) { bestDist = d; bestX = x; bestY = minY; }
        }
        if (maxY <= fieldMax) {
            double d = maxY - y;
            if (d < bestDist) { bestDist = d; bestX = x; bestY = maxY; }
        }

        return new double[]{bestX, bestY};
    }

    private double[] computeSafeCreep(double startX, double startY,
                                      double targetX, double targetY,
                                      double headingRad) {
        double cosH = Math.abs(Math.cos(headingRad));
        double sinH = Math.abs(Math.sin(headingRad));
        if (cosH < 1e-12) cosH = 0.0;
        if (sinH < 1e-12) sinH = 0.0;
        double halfExtentX = ROBOT_FRONT_TO_CENTER_INCHES * cosH + ROBOT_HALF_WIDTH_INCHES * sinH;
        double halfExtentY = ROBOT_FRONT_TO_CENTER_INCHES * sinH + ROBOT_HALF_WIDTH_INCHES * cosH;

        double tSafe = maxSafeFractionInsideBox(
            startX, startY, targetX, targetY,
            halfExtentX + WALL_CREEP_SAFETY_INCHES,
            FIELD_SIZE_INCHES - halfExtentX - WALL_CREEP_SAFETY_INCHES,
            halfExtentY + WALL_CREEP_SAFETY_INCHES,
            FIELD_SIZE_INCHES - halfExtentY - WALL_CREEP_SAFETY_INCHES
        );

        for (PoleRect pole : POLES) {
            double tPole = maxSafeFractionOutsideRect(
                startX, startY, targetX, targetY,
                pole.physMinX - halfExtentX - STRAIGHT_POLE_SAFETY_INCHES,
                pole.physMaxX + halfExtentX + STRAIGHT_POLE_SAFETY_INCHES,
                pole.physMinY - halfExtentY - STRAIGHT_POLE_SAFETY_INCHES,
                pole.physMaxY + halfExtentY + STRAIGHT_POLE_SAFETY_INCHES
            );
            tSafe = Math.min(tSafe, tPole);
        }

        for (StaticObstacleZone flower : FLOWERS) {
            double tFlower = maxSafeFractionOutsideRect(
                startX, startY, targetX, targetY,
                flower.physMinX - halfExtentX - FLOWER_SAFETY_INCHES,
                flower.physMaxX + halfExtentX + FLOWER_SAFETY_INCHES,
                flower.physMinY - halfExtentY - FLOWER_SAFETY_INCHES,
                flower.physMaxY + halfExtentY + FLOWER_SAFETY_INCHES
            );
            tSafe = Math.min(tSafe, tFlower);
        }

        if (midfieldObstacleEnabled) {
            for (StaticObstacleZone line : MIDFIELD_LINES) {
                double tLine = maxSafeFractionOutsideRect(
                    startX, startY, targetX, targetY,
                    line.physMinX - halfExtentX - MIDFIELD_LINE_SAFETY_INCHES,
                    line.physMaxX + halfExtentX + MIDFIELD_LINE_SAFETY_INCHES,
                    line.physMinY - halfExtentY - MIDFIELD_LINE_SAFETY_INCHES,
                    line.physMaxY + halfExtentY + MIDFIELD_LINE_SAFETY_INCHES
                );
                tSafe = Math.min(tSafe, tLine);
            }
        }

        return new double[]{
            startX + tSafe * (targetX - startX),
            startY + tSafe * (targetY - startY)
        };
    }

    private boolean isStagePoseNotOutsideAllObstacles(double x, double y) {
        if (x < WALL_STAGE_CLEARANCE_INCHES || x > FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES
                || y < WALL_STAGE_CLEARANCE_INCHES || y > FIELD_SIZE_INCHES - WALL_STAGE_CLEARANCE_INCHES) {
            return true;
        }
        for (StaticObstacleZone flower : FLOWERS) {
            if (isInsideRect(x, y, flower.mathMinX, flower.mathMaxX, flower.mathMinY, flower.mathMaxY)) return true;
        }
        for (PoleRect pole : POLES) {
            if (pole.containsInZone(x, y)) return true;
        }
        if (midfieldObstacleEnabled) {
            for (StaticObstacleZone line : MIDFIELD_LINES) {
                if (isInsideRect(x, y, line.mathMinX, line.mathMaxX, line.mathMinY, line.mathMaxY)) return true;
            }
        }
        return false;
    }

    private PoleRect findConflictPole(double ballX, double ballY, double stageX, double stageY) {
        for (PoleRect pole : POLES) if (pole.containsInZone(ballX, ballY)) return pole;
        for (PoleRect pole : POLES) if (pole.containsInZone(stageX, stageY)) return pole;
        for (PoleRect pole : POLES) {
            if (segmentIntersectsRect(stageX, stageY, ballX, ballY, pole.physMinX, pole.physMaxX, pole.physMinY, pole.physMaxY)) return pole;
        }
        return null;
    }

    private PolygonZone getDynamicZone(double physMinX, double physMaxX, double physMinY, double physMaxY,
                                       double fullClearance, Pose currentPose, PolygonZone cachedZone) {
        if (!isInsideRect(currentPose.x(), currentPose.y(),
            physMinX - fullClearance, physMaxX + fullClearance,
            physMinY - fullClearance, physMaxY + fullClearance)) {
            return (cachedZone != null) ? cachedZone : new PolygonZone(
                new Point(physMinX - fullClearance, physMinY - fullClearance),
                new Point(physMaxX + fullClearance, physMinY - fullClearance),
                new Point(physMaxX + fullClearance, physMaxY + fullClearance),
                new Point(physMinX - fullClearance, physMaxY + fullClearance)
            );
        }

        double distLeft   = physMinX - currentPose.x();
        double distRight  = currentPose.x() - physMaxX;
        double distBottom = physMinY - currentPose.y();
        double distTop    = currentPose.y() - physMaxY;
        double distToBox  = Math.max(Math.max(distLeft, distRight), Math.max(distBottom, distTop));
        double tempClearance = Math.max(0.1, Math.min(fullClearance, distToBox - 0.1));

        return new PolygonZone(
            new Point(physMinX - tempClearance, physMinY - tempClearance),
            new Point(physMaxX + tempClearance, physMinY - tempClearance),
            new Point(physMaxX + tempClearance, physMaxY + tempClearance),
            new Point(physMinX - tempClearance, physMaxY + tempClearance)
        );
    }

    private List<PolygonZone> buildActiveObstacles(Pose currentPose) {
        List<PolygonZone> activeObstacles = new ArrayList<>();

        for (PoleRect pole : POLES) {
            activeObstacles.add(getDynamicZone(
                    pole.physMinX, pole.physMaxX, pole.physMinY, pole.physMaxY,
                    POLE_STAGE_CLEARANCE_INCHES, currentPose, pole.weaverZone));
        }
        for (StaticObstacleZone zone : ALL_STATIC_OBSTACLES) {
            activeObstacles.add(getDynamicZone(
                    zone.physMinX, zone.physMaxX, zone.physMinY, zone.physMaxY,
                    zone.clearanceInches, currentPose, zone.weaverZone));
        }
        if (midfieldObstacleEnabled) {
            for (StaticObstacleZone line : MIDFIELD_LINES) {
                activeObstacles.add(getDynamicZone(
                        line.physMinX, line.physMaxX, line.physMinY, line.physMaxY,
                        line.clearanceInches, currentPose, line.weaverZone));
            }
        }
        return activeObstacles;
    }

    private Pose computeGapExitPose(Pose currentPose, Pose stagePose) {
        if (RED_POLE_RECT == null || BLUE_POLE_RECT == null) return null;

        // FIX: Add padding to Y clearance to prevent gap exits from being rejected
        double exitClearanceX = Math.max(GAP_EXIT_CLEARANCE_INCHES, POLE_STAGE_CLEARANCE_INCHES + ZONE_MARGIN_INCHES);
        double exitClearanceY = Math.max(GAP_EXIT_CLEARANCE_INCHES, POLE_STAGE_CLEARANCE_INCHES + POLE_LENGTH_PADDING_INCHES + ZONE_MARGIN_INCHES);

        double redCenterX  = (RED_POLE_RECT.physMinX + RED_POLE_RECT.physMaxX) / 2.0;
        double blueCenterX = (BLUE_POLE_RECT.physMinX + BLUE_POLE_RECT.physMaxX) / 2.0;
        double redCenterY  = (RED_POLE_RECT.physMinY + RED_POLE_RECT.physMaxY) / 2.0;
        double blueCenterY = (BLUE_POLE_RECT.physMinY + BLUE_POLE_RECT.physMaxY) / 2.0;

        boolean separatedAlongX = Math.abs(redCenterX - blueCenterX) >= Math.abs(redCenterY - blueCenterY);

        if (separatedAlongX) {
            double gapMinX = Math.min(RED_POLE_RECT.physMaxX, BLUE_POLE_RECT.physMaxX);
            double gapMaxX = Math.max(RED_POLE_RECT.physMinX, BLUE_POLE_RECT.physMinX);
            double spanMinY = Math.min(RED_POLE_RECT.physMinY, BLUE_POLE_RECT.physMinY);
            double spanMaxY = Math.max(RED_POLE_RECT.physMaxY, BLUE_POLE_RECT.physMaxY);

            boolean inGapX = currentPose.x() >= gapMinX && currentPose.x() <= gapMaxX;
            boolean inGapY = currentPose.y() >= (spanMinY - exitClearanceY)
                    && currentPose.y() <= (spanMaxY + exitClearanceY);
            boolean targetLeavesGap = stagePose.y() < spanMinY || stagePose.y() > spanMaxY
                    || stagePose.x() < gapMinX || stagePose.x() > gapMaxX;

            if (inGapX && inGapY && targetLeavesGap) {
                double topExitY = spanMaxY + exitClearanceY;
                double botExitY = spanMinY - exitClearanceY;
                double exitY;
                if (stagePose.y() > spanMaxY) {
                    exitY = topExitY;
                } else if (stagePose.y() < spanMinY) {
                    exitY = botExitY;
                } else {
                    double topCost = Math.abs(topExitY - currentPose.y()) + Math.abs(stagePose.y() - topExitY);
                    double botCost = Math.abs(botExitY - currentPose.y()) + Math.abs(stagePose.y() - botExitY);
                    exitY = (topCost <= botCost) ? topExitY : botExitY;
                }

                double[] safe = clampToSafeStageArea(currentPose.x(), exitY, true);
                if (Math.hypot(safe[0] - currentPose.x(), safe[1] - currentPose.y()) > 0.75) {
                    return new Pose(safe[0], safe[1], currentPose.heading());
                }
            }
        } else {
            double gapMinY = Math.min(RED_POLE_RECT.physMaxY, BLUE_POLE_RECT.physMaxY);
            double gapMaxY = Math.max(RED_POLE_RECT.physMinY, BLUE_POLE_RECT.physMinY);
            double spanMinX = Math.min(RED_POLE_RECT.physMinX, BLUE_POLE_RECT.physMinX);
            double spanMaxX = Math.max(RED_POLE_RECT.physMaxX, BLUE_POLE_RECT.physMaxX);

            boolean inGapY = currentPose.y() >= gapMinY && currentPose.y() <= gapMaxY;
            boolean inGapX = currentPose.x() >= (spanMinX - exitClearanceX)
                    && currentPose.x() <= (spanMaxX + exitClearanceX);
            boolean targetLeavesGap = stagePose.x() < spanMinX || stagePose.x() > spanMaxX
                    || stagePose.y() < gapMinY || stagePose.y() > gapMaxY;

            if (inGapX && inGapY && targetLeavesGap) {
                double rightExitX = spanMaxX + exitClearanceX;
                double leftExitX = spanMinX - exitClearanceX;
                double exitX;
                if (stagePose.x() > spanMaxX) {
                    exitX = rightExitX;
                } else if (stagePose.x() < spanMinX) {
                    exitX = leftExitX;
                } else {
                    double rightCost = Math.abs(rightExitX - currentPose.x()) + Math.abs(stagePose.x() - rightExitX);
                    double leftCost = Math.abs(leftExitX - currentPose.x()) + Math.abs(stagePose.x() - leftExitX);
                    exitX = (rightCost <= leftCost) ? rightExitX : leftExitX;
                }

                double[] safe = clampToSafeStageArea(exitX, currentPose.y(), true);
                if (Math.hypot(safe[0] - currentPose.x(), safe[1] - currentPose.y()) > 0.75) {
                    return new Pose(safe[0], safe[1], currentPose.heading());
                }
            }
        }
        return null;
    }

    private static boolean isNearCornerOrFlower(double x, double y, double thresholdInches) {
        double cornerDx = Math.min(x, FIELD_SIZE_INCHES - x);
        double cornerDy = Math.min(y, FIELD_SIZE_INCHES - y);
        if (Math.hypot(cornerDx, cornerDy) < thresholdInches) {
            return true;
        }

        for (StaticObstacleZone flower : FLOWERS) {
            double fx = Math.max(0.0, Math.max(flower.physMinX - x, x - flower.physMaxX));
            double fy = Math.max(0.0, Math.max(flower.physMinY - y, y - flower.physMaxY));
            if (Math.hypot(fx, fy) < thresholdInches) {
                return true;
            }
        }
        return false;
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    private static boolean isInsideRect(double x, double y, double minX, double maxX, double minY, double maxY) {
        return x >= minX && x <= maxX && y >= minY && y <= maxY;
    }

    private static boolean hitsAnyPhysicalPole(double x1, double y1, double x2, double y2) {
        for (PoleRect pole : POLES) {
            if (segmentIntersectsRect(x1, y1, x2, y2, pole.physMinX, pole.physMaxX, pole.physMinY, pole.physMaxY)) return true;
        }
        for (StaticObstacleZone line : MIDFIELD_LINES) {
            if (segmentIntersectsRect(x1, y1, x2, y2, line.physMinX, line.physMaxX, line.physMinY, line.physMaxY)) return true;
        }
        return false;
    }

    private static final java.util.regex.Pattern POINT_PATTERN =
            java.util.regex.Pattern.compile("Point\\(x=([\\d.eE+-]+),\\s*y=([\\d.eE+-]+)");

    private static final java.util.regex.Pattern CONTROL_POINTS_PATTERN =
            java.util.regex.Pattern.compile("controlPoints=\\[(.*?)\\]");

    private static double[] parsePointCoords(Point p) {
        if (p == null) return null;
        java.util.regex.Matcher m = POINT_PATTERN.matcher(p.toString());
        if (!m.find()) return null;
        try {
            return new double[]{
                    Double.parseDouble(Objects.requireNonNull(m.group(1))),
                    Double.parseDouble(Objects.requireNonNull(m.group(2)))
            };
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static boolean containsNearPoint(List<Point> points, Point candidate, double tolerance) {
        String candStr = candidate.toString();
        double[] candCoords = parsePointCoords(candidate);
        for (Point p : points) {
            if (p.toString().equals(candStr)) return true;
            if (candCoords != null) {
                double[] pc = parsePointCoords(p);
                if (pc != null && Math.hypot(pc[0] - candCoords[0], pc[1] - candCoords[1]) < tolerance) {
                    return true;
                }
            }
        }
        return false;
    }

    private static int findMatchingPointIndex(List<Point> stagingPoints, Point target, boolean[] used) {
        if (target == null) return -1;
        String targetStr = target.toString();

        for (int i = 0; i < stagingPoints.size(); i++) {
            if ((used == null || !used[i]) && stagingPoints.get(i).toString().equals(targetStr)) {
                if (used != null) used[i] = true;
                return i;
            }
        }

        double[] targetCoords = parsePointCoords(target);
        if (targetCoords == null) return -1;

        int bestIdx = -1;
        double bestDist = POINT_MATCH_TOLERANCE_INCHES;
        for (int i = 0; i < stagingPoints.size(); i++) {
            if (used != null && used[i]) continue;
            double[] candCoords = parsePointCoords(stagingPoints.get(i));
            if (candCoords == null) continue;
            double d = Math.hypot(candCoords[0] - targetCoords[0], candCoords[1] - targetCoords[1]);
            if (d < bestDist) {
                bestDist = d;
                bestIdx = i;
            }
        }

        if (bestIdx != -1 && used != null) used[bestIdx] = true;
        return bestIdx;
    }

    private static boolean segmentIntersectsRect(double x1, double y1, double x2, double y2, double minX, double maxX, double minY, double maxY) {
        double dx = x2 - x1, dy = y2 - y1;
        double tMin = 0.0, tMax = 1.0;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {x1 - minX, maxX - x1, y1 - minY, maxY - y1};

        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-9) {
                if (q[i] < 0) return false;
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    if (t > tMax) return false;
                    if (t > tMin) tMin = t;
                } else {
                    if (t < tMin) return false;
                    if (t < tMax) tMax = t;
                }
            }
        }
        return tMin <= tMax;
    }

    private static double maxSafeFractionOutsideRect(double x1, double y1, double x2, double y2, double minX, double maxX, double minY, double maxY) {
        if (isInsideRect(x1, y1, minX, maxX, minY, maxY)) return 0.0;
        double dx = x2 - x1, dy = y2 - y1;
        double tMin = 0.0, tMax = 1.0;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {x1 - minX, maxX - x1, y1 - minY, maxY - y1};

        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-9) {
                if (q[i] < 0) return 1.0;
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    if (t > tMax) return 1.0;
                    if (t > tMin) tMin = t;
                } else {
                    if (t < tMin) return 1.0;
                    if (t < tMax) tMax = t;
                }
            }
        }
        return (tMin <= tMax) ? Math.max(0.0, tMin - 1e-4) : 1.0;
    }

    private static double maxSafeFractionInsideBox(double x1, double y1, double x2, double y2,
                                                   double minX, double maxX, double minY, double maxY) {
        double eps = 1e-4;
        if (x1 < minX - eps || x1 > maxX + eps || y1 < minY - eps || y1 > maxY + eps) return 0.0;
        double dx = x2 - x1, dy = y2 - y1;
        double tSafe = 1.0;
        if (dx < -1e-9 && x2 < minX) tSafe = Math.min(tSafe, Math.max(0.0, (minX - x1) / dx));
        if (dx >  1e-9 && x2 > maxX) tSafe = Math.min(tSafe, Math.max(0.0, (maxX - x1) / dx));
        if (dy < -1e-9 && y2 < minY) tSafe = Math.min(tSafe, Math.max(0.0, (minY - y1) / dy));
        if (dy >  1e-9 && y2 > maxY) tSafe = Math.min(tSafe, Math.max(0.0, (maxY - y1) / dy));
        return Math.max(0.0, tSafe);
    }

    private boolean isRobotBoxClear(double x, double y, double halfExtentX, double halfExtentY) {
        double eps = 1e-4;
        if (x - halfExtentX < WALL_CREEP_SAFETY_INCHES - eps
                || x + halfExtentX > FIELD_SIZE_INCHES - WALL_CREEP_SAFETY_INCHES + eps
                || y - halfExtentY < WALL_CREEP_SAFETY_INCHES - eps
                || y + halfExtentY > FIELD_SIZE_INCHES - WALL_CREEP_SAFETY_INCHES + eps) {
            return false;
        }
        for (StaticObstacleZone flower : FLOWERS) {
            if (x > flower.physMinX - halfExtentX - FLOWER_SAFETY_INCHES
                    && x < flower.physMaxX + halfExtentX + FLOWER_SAFETY_INCHES
                    && y > flower.physMinY - halfExtentY - FLOWER_SAFETY_INCHES
                    && y < flower.physMaxY + halfExtentY + FLOWER_SAFETY_INCHES) {
                return false;
            }
        }
        for (PoleRect pole : POLES) {
            if (x > pole.physMinX - halfExtentX - STRAIGHT_POLE_SAFETY_INCHES
                    && x < pole.physMaxX + halfExtentX + STRAIGHT_POLE_SAFETY_INCHES
                    && y > pole.physMinY - halfExtentY - STRAIGHT_POLE_SAFETY_INCHES
                    && y < pole.physMaxY + halfExtentY + STRAIGHT_POLE_SAFETY_INCHES) {
                return false;
            }
        }
        if (midfieldObstacleEnabled) {
            for (StaticObstacleZone line : MIDFIELD_LINES) {
                if (x > line.physMinX - halfExtentX - MIDFIELD_LINE_SAFETY_INCHES
                        && x < line.physMaxX + halfExtentX + MIDFIELD_LINE_SAFETY_INCHES
                        && y > line.physMinY - halfExtentY - MIDFIELD_LINE_SAFETY_INCHES
                        && y < line.physMaxY + halfExtentY + MIDFIELD_LINE_SAFETY_INCHES) {
                    return false;
                }
            }
        }
        return true;
    }

    private List<Path> extractWeaverPaths(String weaverDebug, double startHeadingRad, double endHeadingRad) {
        List<Path> generatedPaths = new ArrayList<>();
        if (weaverDebug == null || weaverDebug.isEmpty()) return generatedPaths;

        java.util.regex.Matcher blockMatcher = CONTROL_POINTS_PATTERN.matcher(weaverDebug);
        List<List<double[]>> segments = new ArrayList<>();
        int totalUnits = 0;

        while (blockMatcher.find()) {
            String controlPointsStr = blockMatcher.group(1);
            if (controlPointsStr == null) continue;
            List<double[]> pts = new ArrayList<>();
            java.util.regex.Matcher m = POINT_PATTERN.matcher(controlPointsStr);
            while (m.find()) {
                pts.add(new double[]{
                        Double.parseDouble(Objects.requireNonNull(m.group(1))),
                        Double.parseDouble(Objects.requireNonNull(m.group(2)))
                });
            }
            if (pts.size() < 2) continue;
            segments.add(pts);
            totalUnits += ((pts.size() - 1) % 3 == 0 && pts.size() >= 4)
                    ? (pts.size() - 1) / 3
                    : (pts.size() - 1);
        }

        if (segments.isEmpty() || totalUnits == 0) return generatedPaths;

        double delta = endHeadingRad - startHeadingRad;
        int unitIdx = 0;

        for (List<double[]> pts : segments) {
            if ((pts.size() - 1) % 3 == 0 && pts.size() >= 4) {
                int numCurves = (pts.size() - 1) / 3;
                for (int i = 0; i < numCurves; i++) {
                    int idx = i * 3;
                    double h1 = startHeadingRad + delta * ((double) unitIdx / totalUnits);
                    double h2 = startHeadingRad + delta * ((double) (unitIdx + 1) / totalUnits);
                    generatedPaths.add(Paths.curve(
                            new Pose(pts.get(idx)[0], pts.get(idx)[1], h1),
                            new Pose(pts.get(idx + 1)[0], pts.get(idx + 1)[1]),
                            new Pose(pts.get(idx + 2)[0], pts.get(idx + 2)[1]),
                            new Pose(pts.get(idx + 3)[0], pts.get(idx + 3)[1], h2)
                    ));
                    unitIdx++;
                }
            } else {
                for (int i = 0; i < pts.size() - 1; i++) {
                    double h1 = startHeadingRad + delta * ((double) unitIdx / totalUnits);
                    double h2 = startHeadingRad + delta * ((double) (unitIdx + 1) / totalUnits);
                    Pose pA = new Pose(pts.get(i)[0], pts.get(i)[1], h1);
                    Pose pB = new Pose(pts.get(i + 1)[0], pts.get(i + 1)[1], h2);
                    if (Math.hypot(pB.x() - pA.x(), pB.y() - pA.y()) > 0.1) {
                        generatedPaths.add(Paths.line(pA, pB));
                    }
                    unitIdx++;
                }
            }
        }

        return generatedPaths;
    }
}