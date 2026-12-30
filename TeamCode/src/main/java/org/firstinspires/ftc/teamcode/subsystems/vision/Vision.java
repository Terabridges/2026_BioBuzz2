package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.utility.visionUtility.DetectedBall;
import org.firstinspires.ftc.teamcode.utility.visionUtility.TrackingControl;
import org.psilynx.psikit.core.Logger;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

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

    private List<LLResultTypes.DetectorResult> detectorResults() {
        return Optional.ofNullable(latest).map(LLResult::getDetectorResults).orElseGet(Collections::emptyList);
    }

    public List<LLResultTypes.DetectorResult> getRawDetectorResults() {
        return detectorResults();
    }

    /**
     * Converts camera detections to global field coordinates via DetectedBall and pushes them to TrackingControl.
     */
    /**
     * Converts camera detections to global field coordinates using latency-compensated Odometry.
     */
    public void pushDetectionsToTracker(Pose currentPose, Velocity currentVelocity) {
        if (!hasTarget()) return;

        // Standard FTC Limelight 3A latency (Capture + Pipeline + Network)
        double latencySec = 0.025;

        // Rewind the robot's pose to exactly when the picture was taken
        Pose compensatedCameraPose = new Pose(
                currentPose.x() - (currentVelocity.vx * latencySec),
                currentPose.y() - (currentVelocity.vy * latencySec),
                currentPose.heading() - (currentVelocity.omega * latencySec)
        );

        // 1. Collect all detections from this specific camera frame
        List<DetectedBall> frameDetections = new ArrayList<>();
        for (LLResultTypes.DetectorResult result : detectorResults()) {
            DetectedBall ball = new DetectedBall(result, compensatedCameraPose);
            if (ball.isValid()) {
                frameDetections.add(ball);
            }
        }

        // 2. Feed the entire frame to the tracking memory for filtering/velocity updates
        TrackingControl.getInstance().processDetections(frameDetections);
    }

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
        try (Logger.TimedBlock ignored = Logger.timeMs("LoopTimes (ms)/Vision/Limelight")) {
            limelightUpdate();
        }
        try (Logger.TimedBlock ignored = Logger.timeMs("LoopTimes (ms)/Vision/HuskyLens")) {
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
