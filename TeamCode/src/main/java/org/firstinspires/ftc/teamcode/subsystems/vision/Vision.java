package org.firstinspires.ftc.teamcode.subsystems.vision;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.utility.Utility;
import org.firstinspires.ftc.teamcode.utility.visionUtility.Cluster;
import org.firstinspires.ftc.teamcode.utility.visionUtility.DetectedBall;
import org.psilynx.psikit.core.Logger;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.stream.Collectors;

public class Vision implements Subsystem {

    //-------------Hardware------------
    private Limelight3A limelight;
    private HuskyLens huskyLens;
    private Utility util;

    //-------------Software-------------
    private LLResult latest;
    private int pipeline = 0;

    private boolean huskyLensReady;
    private HuskyLens.Block[] huskyLensTags = new HuskyLens.Block[0];
    // Reading the HuskyLens is an I2C transaction every loop: ~10 ms median, up to 120 ms (2026-12-06 13:51
    // rlog). Nothing in TeleOp uses it yet, so MainTeleOp turns it off. Vision is a singleton, so stop() turns
    // it back on for the next OpMode.
    private boolean huskyLensEnabled = true;

    //--------Constructor--------
    private Vision(HardwareMap map) {
        limelight = map.get(Limelight3A.class, "limelight");
        huskyLens = map.tryGet(HuskyLens.class, "huskylens");
        util = new Utility();
    }
    private static Vision instance = null;
    public static Vision getInstance(HardwareMap map) {
        if (instance == null) {
            instance = new Vision(map);
        }

        return instance;
    }

    //---------Methods-----------
    private void limelightInit() {
        limelight.pipelineSwitch(pipeline);
        limelight.start();
    }

    private void limelightUpdate() {
        latest = limelight.getLatestResult();
    }

    //---------HuskyLens AprilTags-----------
    private void huskyLensInit() {
        huskyLensTags = new HuskyLens.Block[0];
        huskyLensReady = huskyLensEnabled && huskyLens != null && huskyLens.knock();
        if (huskyLensReady) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        }
    }

    private void huskyLensUpdate() {
        if (!huskyLensReady) return;
        List<HuskyLens.Block> detected = new ArrayList<>();
        for (HuskyLens.Block tag : huskyLens.blocks()) {
            // The SDK can leave null entries for incomplete tag responses.
            if (tag != null) detected.add(tag);
        }
        huskyLensTags = detected.toArray(new HuskyLens.Block[0]);
    }

    public boolean isHuskyLensReady() {
        return huskyLensReady;
    }

    /**
     * Turns HuskyLens reading on or off (on by default). Off: init() skips it and update() never reads it, so
     * it costs no loop time. Set before init(); stop() turns it back on.
     */
    public void setHuskyLensEnabled(boolean enabled) {
        huskyLensEnabled = enabled;
        if (!enabled) {
            huskyLensReady = false;
            huskyLensTags = new HuskyLens.Block[0];
        }
    }

    public boolean hasHuskyLensTag() {
        return huskyLensTags.length > 0;
    }

    /** Uses the HuskyLens learned ID, not the official printed AprilTag number. */
    public boolean hasHuskyLensTag(int learnedId) {
        return getHuskyLensTag(learnedId) != null;
    }

    /** Latest raw detections: id, center x/y, width/height, and left/top in pixels. */
    public HuskyLens.Block[] getHuskyLensTags() {
        return huskyLensTags.clone();
    }

    /** Returns the first detection with this learned ID, or null if not detected. */
    public HuskyLens.Block getHuskyLensTag(int learnedId) {
        for (HuskyLens.Block tag : huskyLensTags) {
            if (tag.id == learnedId) return tag;
        }
        return null;
    }


    public boolean hasTarget() {
        return latest != null && latest.isValid();
    }

    public double getTx() {
        return (hasTarget() ? latest.getTxNC() : 0);
    }

    public double getTy() {
        return (hasTarget() ? latest.getTyNC() : 0);
    }

    public double getArea() {
        return (hasTarget() ? latest.getTa() : 0);
    }

    public int getCurrentTagId()
    {
        if (!hasTarget() || latest.getFiducialResults().isEmpty()) {
            return -1;
        }
        return latest.getFiducialResults().get(0).getFiducialId();
    }

//    public Optional<Pose3D> getLatestBotPose()
//    {
//        Optional<LLResult> latestOpt = Optional.ofNullable(latest);
//
//        Optional<Pose3D> foo = latestOpt.map(LLResult::getBotpose_MT2);
//        if (foo.isEmpty()) {
//            return latestOpt.map(LLResult::getBotpose);
//        }
//
//        return foo;
//    }

    private List<LLResultTypes.DetectorResult> detectorResults() {
        return Optional.ofNullable(latest).map(LLResult::getDetectorResults).orElseGet(Collections::emptyList);
    }

    public List<Cluster> getClusters(Pose robotPose) {
        List<DetectedBall> balls = detectorResults()
                .stream()
                .map(res -> new DetectedBall(res, robotPose))
                .collect(Collectors.toList()
                );

        List<Cluster> clusters = new ArrayList<>();

        for (DetectedBall ball : balls) {
            boolean added = false;

            for (Cluster cluster : clusters) {
                if (cluster.belongs(ball)) {
                    cluster.add(ball);
                    added = true;
                    break;
                }
            }

            if (!added) {
                Cluster newCluster = new Cluster();
                newCluster.add(ball);
                clusters.add(newCluster);
            }
        }

        return clusters;
    }

    public Optional<Cluster> getBestCluster(Pose robotPose) {
        return getClusters(robotPose).stream()
                .max(Comparator.comparingDouble(Cluster::score));
    }

    public double[] getBestClusterPixels(Pose robotPose) {
        Optional<Cluster> bestOpt = getBestCluster(robotPose);

        if (bestOpt.isPresent()) {
            Cluster best = bestOpt.get();
            DetectedBall firstBall = best.getBalls().get(0);
            return new double[]{ firstBall.getCameraX(), firstBall.getCameraY() };
        }

        return new double[]{ 0.0, 0.0 };
    }

    public Pose getBestClusterPose(Pose robotPose, double offsetInches) {
        return getBestCluster(robotPose).map(cluster -> {
            double targetX = cluster.getCenterX();
            double targetY = cluster.getCenterY();

            double deltaX = targetX - robotPose.x();
            double deltaY = targetY - robotPose.y();
            double targetHeadingRad = Math.atan2(deltaY, deltaX);

            // Back off by offsetInches along the approach angle
            double approachX = targetX - (offsetInches * Math.cos(targetHeadingRad));
            double approachY = targetY - (offsetInches * Math.sin(targetHeadingRad));

            return new Pose(approachX, approachY, targetHeadingRad);
        }).orElse(null);
    }

    public Pose getBestClusterPose(Pose robotPose) {
        return getBestClusterPose(robotPose, 0.0);
    }

    private boolean isStraightLineSafe(Pose start, Pose end, Pose supportStart, Pose supportEnd, double clearance) {
        double supportX = supportStart.x();
        double supportMinY = Math.min(supportStart.y(), supportEnd.y());
        double supportMaxY = Math.max(supportStart.y(), supportEnd.y());

        if ((start.x() - supportX) * (end.x() - supportX) < 0) {
            double t = (supportX - start.x()) / (end.x() - start.x());
            double crossY = start.y() + t * (end.y() - start.y());
            if (crossY >= supportMinY - clearance && crossY <= supportMaxY + clearance) {
                return false;
            }
        }

        int steps = 40;
        for (int i = 0; i <= steps; i++) {
            double t = i / (double) steps;
            double px = start.x() + (end.x() - start.x()) * t;
            double py = start.y() + (end.y() - start.y()) * t;

            if (distanceToVerticalSegment(px, py, supportX, supportMinY, supportMaxY) < clearance) {
                return false;
            }
        }
        return true;
    }

    private double distanceToVerticalSegment(double px, double py, double lineX, double minY, double maxY) {
        double closestY = Math.max(minY, Math.min(py, maxY));
        return Math.hypot(px - lineX, py - closestY);
    }

    private boolean segmentHitsBar(double x1, double y1, double x2, double y2,
                                   double barX, double halfWidth, double minY, double maxY) {
        double minX = barX - halfWidth;
        double maxX = barX + halfWidth;
        double t0 = 0.0, t1 = 1.0;
        double dx = x2 - x1;
        double dy = y2 - y1;

        if (Math.abs(dx) < 1e-9) {
            if (x1 < minX || x1 > maxX) return false;
        } else {
            double tx1 = (minX - x1) / dx;
            double tx2 = (maxX - x1) / dx;
            t0 = Math.max(t0, Math.min(tx1, tx2));
            t1 = Math.min(t1, Math.max(tx1, tx2));
            if (t0 > t1) return false;
        }

        if (Math.abs(dy) < 1e-9) {
            if (y1 < minY || y1 > maxY) return false;
        } else {
            double ty1 = (minY - y1) / dy;
            double ty2 = (maxY - y1) / dy;
            t0 = Math.max(t0, Math.min(ty1, ty2));
            t1 = Math.min(t1, Math.max(ty1, ty2));
            if (t0 > t1) return false;
        }

        return true;
    }

    private Pose evalCubic(Pose p0, Pose p1, Pose p2, Pose p3, double t) {
        double u = 1.0 - t;
        double x = (u * u * u) * p0.x()
                + 3.0 * (u * u) * t * p1.x()
                + 3.0 * u * (t * t) * p2.x()
                + (t * t * t) * p3.x();
        double y = (u * u * u) * p0.y()
                + 3.0 * (u * u) * t * p1.y()
                + 3.0 * u * (t * t) * p2.y()
                + (t * t * t) * p3.y();
        return new Pose(x, y);
    }

    private double wrapAngle(double angle) {
        if (!Double.isFinite(angle)) return 0.0;
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    // Replaced trig-wrapping with rigid while-loops to completely prevent 360-degree spins
    private double unwrapNear(double target, double current) {
        double diff = target - current;
        while (diff > Math.PI) diff -= 2 * Math.PI;
        while (diff < -Math.PI) diff += 2 * Math.PI;
        return current + diff;
    }

    private double clampAngleAround(double angle, double center, double maxOffsetRad) {
        double diff = angle - center;
        while (diff > Math.PI) diff -= 2 * Math.PI;
        while (diff < -Math.PI) diff += 2 * Math.PI;

        diff = Math.max(-maxOffsetRad, Math.min(maxOffsetRad, diff));
        return center + diff;
    }

    private double computeTargetHeading(
            Pose robotPose,
            Pose pickupPose,
            Pose aimBall,
            Pose approachOrigin,
            double pathExitHeading,
            double maxAimOffsetRad
    ) {
        double sideClampDist = Math.abs(aimBall.x() - pickupPose.x());
        double aimHeading;

        if (sideClampDist > 1.5) {
            // Anti-Singularity Check: If perfectly on top of the point, keep the exit heading
            if (Math.hypot(aimBall.x() - pickupPose.x(), aimBall.y() - pickupPose.y()) < 1.0) {
                aimHeading = pathExitHeading;
            } else {
                aimHeading = Math.atan2(aimBall.y() - pickupPose.y(), aimBall.x() - pickupPose.x());
            }
        } else {
            double aimDist = Math.hypot(aimBall.x() - approachOrigin.x(), aimBall.y() - approachOrigin.y());
            aimHeading = (aimDist >= 1.0)
                    ? Math.atan2(aimBall.y() - approachOrigin.y(), aimBall.x() - approachOrigin.x())
                    : pathExitHeading;
        }

        return unwrapNear(clampAngleAround(aimHeading, pathExitHeading, maxAimOffsetRad), robotPose.heading());
    }

    private double scoreCubicCandidate(Pose p0, Pose p1, Pose p2, Pose p3, double clearance) {
        final double RED_X = 46.5;
        final double BLUE_X = 95.0;
        final double SUPPORT_MIN_Y = 51.0;
        final double SUPPORT_MAX_Y = 90.0;
        final double BAR_HALF_WIDTH = 1.5;
        final double WALL_MIN = 10.0;
        final double WALL_MAX = 134.0;

        int samples = 32;
        double score = 0.0;
        double length = 0.0;
        double minYBound = Math.min(p0.y(), p3.y());
        double maxYBound = Math.max(p0.y(), p3.y());
        Pose prev = p0;

        for (int i = 1; i <= samples; i++) {
            double t = i / (double) samples;
            Pose pt = evalCubic(p0, p1, p2, p3, t);
            double px = pt.x();
            double py = pt.y();

            length += Math.hypot(px - prev.x(), py - prev.y());

            // True segment-vs-bar collision check so curves can't sneak between sample points
            if (segmentHitsBar(prev.x(), prev.y(), px, py, RED_X, BAR_HALF_WIDTH, SUPPORT_MIN_Y, SUPPORT_MAX_Y)
                    || segmentHitsBar(prev.x(), prev.y(), px, py, BLUE_X, BAR_HALF_WIDTH, SUPPORT_MIN_Y, SUPPORT_MAX_Y)) {
                score += 1_000_000.0;
            }
            prev = pt;

            if (py < minYBound) score += (minYBound - py) * 1.5;
            if (py > maxYBound) score += (py - maxYBound) * 1.5;

            if (px < WALL_MIN) score += (WALL_MIN - px) * 50.0;
            else if (px > WALL_MAX) score += (px - WALL_MAX) * 50.0;
            if (py < WALL_MIN) score += (WALL_MIN - py) * 50.0;
            else if (py > WALL_MAX) score += (py - WALL_MAX) * 50.0;

            double dRed = distanceToVerticalSegment(px, py, RED_X, SUPPORT_MIN_Y, SUPPORT_MAX_Y);
            double dBlue = distanceToVerticalSegment(px, py, BLUE_X, SUPPORT_MIN_Y, SUPPORT_MAX_Y);

            if (dRed < clearance) score += (clearance - dRed) * 200.0;
            if (dBlue < clearance) score += (clearance - dBlue) * 200.0;
        }

        return score + length;
    }

    public Path driveToBestCluster(Pose robotPose, Pose clusterPose) {
        return driveToBestCluster(robotPose, clusterPose, clusterPose, clusterPose);
    }

    public Path driveToBestCluster(Pose robotPose, Pose clusterPose, Pose actualBallPose) {
        return driveToBestCluster(robotPose, clusterPose, clusterPose, actualBallPose);
    }

    public Path driveToBestCluster(Pose robotPose, Pose safeTarget, Pose baseTarget, Pose actualBallPose) {
        final double RED_X = 46.5;
        final double BLUE_X = 95.0;
        Pose redSupportStart = new Pose(RED_X, 51.0);
        Pose redSupportEnd = new Pose(RED_X, 90.0);
        Pose blueSupportStart = new Pose(BLUE_X, 51.0);
        Pose blueSupportEnd = new Pose(BLUE_X, 90.0);

        final double CLEARANCE = 10.4;
        // 95° lets the intake turn straight toward a ball sitting flush beside the bar
        final double MAX_AIM_OFFSET_RAD = Math.toRadians(95.0);

        Pose aimBall = (actualBallPose != null) ? actualBallPose : safeTarget;
        Pose pickupPose = (baseTarget != null) ? baseTarget : safeTarget;

        boolean notSafeRed = !isStraightLineSafe(robotPose, safeTarget, redSupportStart, redSupportEnd, CLEARANCE);
        boolean notSafeBlue = !isStraightLineSafe(robotPose, safeTarget, blueSupportStart, blueSupportEnd, CLEARANCE);

        // 1. Straight-line branch
        if (!notSafeRed && !notSafeBlue) {
            double lineHeading = Math.atan2(safeTarget.y() - robotPose.y(), safeTarget.x() - robotPose.x());
            double alignedHeading = computeTargetHeading(robotPose, pickupPose, aimBall, robotPose, lineHeading, MAX_AIM_OFFSET_RAD);
            Pose alignedTarget = new Pose(safeTarget.x(), safeTarget.y(), alignedHeading);
            return line(robotPose, alignedTarget).linear(robotPose, alignedTarget);
        }

        // 2. Bounded candidate cubic Bezier router (O(1), no while loops)
        boolean crossesRed = (robotPose.x() - RED_X) * (safeTarget.x() - RED_X) < 0;
        boolean crossesBlue = (robotPose.x() - BLUE_X) * (safeTarget.x() - BLUE_X) < 0;

        double[] flares = {11.0, 15.0, 20.0, 26.0};
        double[] bottomYs = {35.0, 22.0, 10.0, -5.0, -20.0};
        double[] topYs = {106.0, 118.0, 130.0, 145.0, 160.0};

        Pose bestC1 = new Pose(robotPose.x(), 20.0);
        Pose bestC2 = new Pose(safeTarget.x(), 20.0);
        double bestScore = Double.POSITIVE_INFINITY;

        if (!crossesRed && !crossesBlue) {
            double barX = (notSafeRed && !notSafeBlue) ? RED_X
                    : ((notSafeBlue && !notSafeRed) ? BLUE_X
                    : (Math.abs(robotPose.x() - RED_X) < Math.abs(robotPose.x() - BLUE_X) ? RED_X : BLUE_X));
            boolean onLeft = ((robotPose.x() + safeTarget.x()) / 2.0) < barX;
            double y1 = robotPose.y() + 0.25 * (safeTarget.y() - robotPose.y());
            double y2 = robotPose.y() + 0.75 * (safeTarget.y() - robotPose.y());

            for (double flare : flares) {
                double c1X = onLeft ? Math.min(robotPose.x(), barX - flare) : Math.max(robotPose.x(), barX + flare);
                double c2X = onLeft ? Math.min(safeTarget.x(), barX - flare) : Math.max(safeTarget.x(), barX + flare);
                Pose c1 = new Pose(c1X, y1);
                Pose c2 = new Pose(c2X, y2);
                double s = scoreCubicCandidate(robotPose, c1, c2, safeTarget, CLEARANCE);
                if (s < bestScore) {
                    bestScore = s;
                    bestC1 = c1;
                    bestC2 = c2;
                }
            }
        }

        for (double flare : flares) {
            double c1X = computeFlaredX(robotPose.x(), safeTarget.x(), notSafeRed, notSafeBlue, flare, RED_X, BLUE_X);
            double c2X = computeFlaredX(safeTarget.x(), robotPose.x(), notSafeRed, notSafeBlue, flare, RED_X, BLUE_X);

            for (double by : bottomYs) {
                Pose c1 = new Pose(c1X, by);
                Pose c2 = new Pose(c2X, by);
                double s = scoreCubicCandidate(robotPose, c1, c2, safeTarget, CLEARANCE);
                if (s < bestScore) {
                    bestScore = s;
                    bestC1 = c1;
                    bestC2 = c2;
                }
            }

            for (double ty : topYs) {
                Pose c1 = new Pose(c1X, ty);
                Pose c2 = new Pose(c2X, ty);
                double s = scoreCubicCandidate(robotPose, c1, c2, safeTarget, CLEARANCE);
                if (s < bestScore) {
                    bestScore = s;
                    bestC1 = c1;
                    bestC2 = c2;
                }
            }
        }

        // 3. Final heading pointed at the actual ball
        double exitHeading = Math.atan2(safeTarget.y() - bestC2.y(), safeTarget.x() - bestC2.x());
        double alignedHeading = computeTargetHeading(robotPose, pickupPose, aimBall, bestC2, exitHeading, MAX_AIM_OFFSET_RAD);

        Pose alignedTarget = new Pose(safeTarget.x(), safeTarget.y(), alignedHeading);
        return curve(robotPose, bestC1, bestC2, alignedTarget).linear(robotPose, alignedTarget);
    }

    private double computeFlaredX(double x, double otherX, boolean blockRed, boolean blockBlue, double flare, double redX, double blueX) {
        if (blockRed && !blockBlue) {
            // Keep control point on x's own side unless x is dead-on the bar centerline
            boolean goLeft = (Math.abs(x - redX) > 0.1) ? (x < redX) : (otherX < redX);
            return goLeft ? Math.min(x, redX - flare) : Math.max(x, redX + flare);
        }
        if (blockBlue && !blockRed) {
            boolean goLeft = (Math.abs(x - blueX) > 0.1) ? (x < blueX) : (otherX < blueX);
            return goLeft ? Math.min(x, blueX - flare) : Math.max(x, blueX + flare);
        }
        // Both bars blocked: flare outward when outside, or safely inside the middle corridor when between them
        if (x < redX) return Math.min(x, redX - flare);
        if (x > blueX) return Math.max(x, blueX + flare);
        double midX = (redX + blueX) / 2.0;
        if (x < midX) {
            return Math.min(blueX - 11.0, Math.max(x, redX + flare));
        } else {
            return Math.max(redX + 11.0, Math.min(x, blueX - flare));
        }
    }

    //TODO: Solve problem where driving directly to pollen may not be possible and trying to create a new path on top of existing path could be catastrophic

    //---------Interface Methods---------
    @Override
    public void init() {
        huskyLensInit();
        limelightInit();
    }

    @Override
    public void logPsiKitData() {
        Logger.recordOutput("Has Target?", hasTarget());
        Logger.recordOutput("Object(s) Tx:", getTx());
        Logger.recordOutput("Objects(s) Ty: ", getTy());
        Logger.recordOutput("Object(s) Area:", getArea());
    }

    @Override
    public void update() {
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Vision/Limelight")) {
            limelightUpdate();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Vision/HuskyLens")) {
            huskyLensUpdate();
        }
    }

    @Override
    public void stop() {
        huskyLensTags = new HuskyLens.Block[0];
        huskyLensReady = false;
        huskyLensEnabled = true; // the next OpMode decides for itself
        limelight.stop();
    }

}
