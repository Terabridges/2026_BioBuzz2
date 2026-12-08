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

    public Path driveToBestCluster(Pose robotPose, Pose clusterPose) {
        // Define the physical boundaries of the Biobuzz supports
        Pose redSupportStart = new Pose(46.5, 51.0);
        Pose redSupportEnd = new Pose(46.5, 90.0);
        Pose blueSupportStart = new Pose(95.0, 51.0);
        Pose blueSupportEnd = new Pose(95.0, 90.0);

        double redY = robotPose.y();
        double blueY = robotPose.y();

        // Bend direction logic
        double avgY = (robotPose.y() + clusterPose.y()) / 2.0;
        double shiftAmt = (avgY > 72) ? 1.5 : -1.5;

        // Flare control points outward for high speed
        double FLARE_INCHES = 12.0;
        double redControlX = 46.5 - FLARE_INCHES;
        double blueControlX = 95.0 + FLARE_INCHES;

        Pose midPose = new Pose((robotPose.x() + clusterPose.x()) / 2, (robotPose.y() + clusterPose.y()) / 2);

        boolean notSafeRed = util.getShortestDistanceVertical(robotPose, midPose, clusterPose, redSupportStart, redSupportEnd) < 9.0;
        boolean notSafeBlue = util.getShortestDistanceVertical(robotPose, midPose, clusterPose, blueSupportStart, blueSupportEnd) < 9.0;

        boolean buildRedCurve = notSafeRed;
        boolean buildBlueCurve = notSafeBlue;

        while (notSafeRed || notSafeBlue) {
            if (notSafeRed) redY += shiftAmt;
            if (notSafeBlue) blueY += shiftAmt;

            Pose redControl = new Pose(redControlX, redY);
            Pose blueControl = new Pose(blueControlX, blueY);

            if (buildRedCurve && buildBlueCurve) {
                notSafeRed = util.getCubicShortestDistanceVertical(robotPose, redControl, blueControl, clusterPose, redSupportStart, redSupportEnd) < 9.0;
                notSafeBlue = util.getCubicShortestDistanceVertical(robotPose, redControl, blueControl, clusterPose, blueSupportStart, blueSupportEnd) < 9.0;
            } else if (buildRedCurve) {
                notSafeRed = util.getShortestDistanceVertical(robotPose, redControl, clusterPose, redSupportStart, redSupportEnd) < 11.0;
            } else {
                notSafeBlue = util.getShortestDistanceVertical(robotPose, blueControl, clusterPose, blueSupportStart, blueSupportEnd) < 11.0;
            }

            if (Math.abs(redY - robotPose.y()) > 72 || Math.abs(blueY - robotPose.y()) > 72) break;
        }

        // --- NEW: Calculate un-normalized heading based on path branch ---
        double rawHeading;
        if (buildRedCurve && buildBlueCurve) {
            rawHeading = Math.atan2(clusterPose.y() - blueY, clusterPose.x() - blueControlX);
        } else if (buildRedCurve) {
            rawHeading = Math.atan2(clusterPose.y() - redY, clusterPose.x() - redControlX);
        } else if (buildBlueCurve) {
            rawHeading = Math.atan2(clusterPose.y() - blueY, clusterPose.x() - blueControlX);
        } else {
            rawHeading = Math.atan2(clusterPose.y() - robotPose.y(), clusterPose.x() - robotPose.x());
        }

        // --- NEW: Normalize heading to prevent 360-degree unwinding ---
        double currentHeading = robotPose.heading();
        while (rawHeading - currentHeading > Math.PI) rawHeading -= 2 * Math.PI;
        while (rawHeading - currentHeading < -Math.PI) rawHeading += 2 * Math.PI;

        Pose alignedTarget = new Pose(clusterPose.x(), clusterPose.y(), rawHeading);

        // Build the PedroPathing Path
        if (buildRedCurve && buildBlueCurve) {
            return curve(robotPose, new Pose(redControlX, redY), new Pose(blueControlX, blueY), alignedTarget).linear(robotPose, alignedTarget);
        } else if (buildRedCurve) {
            return curve(robotPose, new Pose(redControlX, redY), alignedTarget).linear(robotPose, alignedTarget);
        } else if (buildBlueCurve) {
            return curve(robotPose, new Pose(blueControlX, blueY), alignedTarget).linear(robotPose, alignedTarget);
        } else {
            return line(robotPose, alignedTarget).linear(robotPose, alignedTarget);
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
