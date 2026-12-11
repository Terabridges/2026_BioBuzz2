package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.utility.visionUtility.Cluster;
import org.firstinspires.ftc.teamcode.utility.visionUtility.DetectedBall;
import org.psilynx.psikit.core.Logger;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;
import java.util.stream.Collectors;

public class Vision implements Subsystem {

    //-------------Hardware------------
    private Limelight3A limelight;
    private HuskyLens huskyLens;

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
     * Latest HuskyLens detections for the rlog: learned IDs (not printed tag numbers) and each tag's center and
     * size in pixels, in the same order. Empty arrays when nothing is seen or the HuskyLens is off.
     */
    public void logHuskyLens() {
        if (!Logger.isRunning()) return;
        int n = huskyLensTags.length;
        int[] ids = new int[n];
        double[] x = new double[n], y = new double[n], width = new double[n], height = new double[n];
        for (int i = 0; i < n; i++) {
            HuskyLens.Block tag = huskyLensTags[i];
            ids[i] = tag.id;
            x[i] = tag.x;
            y[i] = tag.y;
            width[i] = tag.width;
            height[i] = tag.height;
        }
        Logger.recordOutput("HuskyLens/Enabled", huskyLensEnabled);
        Logger.recordOutput("HuskyLens/Ready", huskyLensReady);
        Logger.recordOutput("HuskyLens/TagCount", n);
        Logger.recordOutput("HuskyLens/LearnedIds", ids);
        Logger.recordOutput("HuskyLens/X", x);
        Logger.recordOutput("HuskyLens/Y", y);
        Logger.recordOutput("HuskyLens/Width", width);
        Logger.recordOutput("HuskyLens/Height", height);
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
        List<Cluster> clusters = getClusters(robotPose);

        Optional<Cluster> bestCluster = Optional.empty();
        double maxScore  = Double.NEGATIVE_INFINITY;

        for (Cluster cluster: clusters) {
            double currentScore = cluster.score();
            if (currentScore > maxScore) {
                maxScore = currentScore;
                bestCluster = Optional.of(cluster);
            }
        }

        return bestCluster;
    }

    public Optional<Pose> getBestClusterPose(Pose robotPose, double offsetInches) {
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
        });
    }

    public Optional<Pose> getBestClusterPose(Pose robotPose) {
        return getBestClusterPose(robotPose, 0.0);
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
