package org.firstinspires.ftc.teamcode.control.vision;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.Control;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;
import org.firstinspires.ftc.teamcode.utility.visionUtility.DetectedBall;
import org.firstinspires.ftc.teamcode.utility.visionUtility.TrackingControl;

import java.util.List;

/** Shared vision telemetry. Dataset capture belongs to VisionSnapshotCollector. */
public class VisionControl implements Control {
    private static final int MIN_FETCH_LIMIT = 1; // change to 0 if 0 means unlimited
    private static final int MAX_FETCH_LIMIT = 4;
    private static final double CANCEL_STICK_DEADBAND = 0.1;

    Vision vision;
    Follower follower;
    Gamepad gp1;
    Gamepad gp2;
    EdgeDetector driveToPose;
    EdgeDetector clearHistory;
    EdgeDetector midfieldOn;
    EdgeDetector fetchLimitIncrease, fetchLimitDecrease;

    TrackingControl trackingControl;
    int ballsToFetch = 4; // start at 1 for safer initial TeleOp tests

    private boolean wasAutoFetching = false;
    private boolean manualCancel = false;

    public VisionControl(Vision vision, Follower follower, Gamepad gp1, Gamepad gp2) {
        this.vision = vision;
        this.follower = follower;
        this.gp1 = gp1;
        this.gp2 = gp2;

        trackingControl = TrackingControl.getInstance();
        trackingControl.setFetchLimit(ballsToFetch);

        driveToPose = new EdgeDetector(() -> {
            boolean alreadyFetching = trackingControl.isAutoFetching();
            manualCancel = false;
            trackingControl.startFetching();
            if (!alreadyFetching && !trackingControl.isAutoFetching()) {
                gp1.rumble(1.0, 1.0, 500);
            }
        });
        midfieldOn = new EdgeDetector(trackingControl::toggleMidfieldObstacle);
        fetchLimitIncrease = new EdgeDetector(() -> {
            if (ballsToFetch < MAX_FETCH_LIMIT) {
                ballsToFetch++;
                trackingControl.setFetchLimit(ballsToFetch);
            }
        });
        fetchLimitDecrease = new EdgeDetector(() -> {
            if (ballsToFetch > MIN_FETCH_LIMIT) {
                ballsToFetch--;
                trackingControl.setFetchLimit(ballsToFetch);
            }
        });
        clearHistory = new EdgeDetector(() -> {
            if (trackingControl.isAutoFetching()) {
                manualCancel = true;
                trackingControl.cancelFetching();
            }
            trackingControl.clearAll();
        });
    }

    @Override
    public void update() {
        // 1. First, pull the raw hardware data from the Limelight
        vision.update();

        // 2. Immediately push that data to the tracker, synchronized with current odometry
        vision.pushDetectionsToTracker(follower.pose(), follower.velocity());

        // 3. Process driver inputs
        fetchLimitIncrease.update(gp2.right_trigger_pressed);
        fetchLimitDecrease.update(gp2.left_trigger_pressed);

        driveToPose.update(gp1.start);
        clearHistory.update(gp1.back);
        midfieldOn.update(gp2.start);

        boolean driverIntervention = Math.abs(gp1.left_stick_y) > CANCEL_STICK_DEADBAND ||
                Math.abs(gp1.left_stick_x) > CANCEL_STICK_DEADBAND ||
                Math.abs(gp1.right_stick_x) > CANCEL_STICK_DEADBAND;

        if (trackingControl.isAutoFetching() && driverIntervention) {
            manualCancel = true;
            trackingControl.cancelFetching();
        }

        updateFetchRumble();
    }

    private void updateFetchRumble() {
        boolean fetchingNow = trackingControl.isAutoFetching();

        if (wasAutoFetching && !fetchingNow) {
            if (manualCancel) {
                manualCancel = false;
            } else {
                String lastError = trackingControl.getLastError();
                boolean hadError = lastError != null && !"NONE".equals(lastError);
                if (hadError) {
                    gp1.rumble(1.0, 1.0, 500); // Heavy rumble: stall or path failure
                } else {
                    gp1.rumbleBlips(2);          // Double-blip: finished cleanly
                }
            }
        }

        wasAutoFetching = fetchingNow;
    }

    @Override
    public void addTelemetry(Telemetry t) {
        Pose targetPose = null;
        if (trackingControl.activePlan != null) {
            targetPose = trackingControl.activePlan.stagePose;
        } else if (!trackingControl.getPreviewSequence().isEmpty()) {
            targetPose = trackingControl.getPreviewSequence().get(0);
        }

        Pose robotPose = follower.pose();
        if (robotPose != null) {
            t.addData("Robot Pose", "X: %.1f, Y: %.1f, H: %.1f°",
                    robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading()));
        }

        t.addData("Auto Fetching?", trackingControl.isAutoFetching());
        t.addData("Fetch Limit", ballsToFetch);
        t.addData("Tracked Balls", trackingControl.getTrackedBallCount());
        t.addData("Detected Ball List", trackingControl.getTrackedBalls());
        t.addData("Preview Sequence Count", trackingControl.getPreviewSequence().size());
        t.addData("Preview Path Ready?", trackingControl.getPreviewPath() != null);
        t.addData("Last Error", trackingControl.getLastError());

        if (trackingControl.activePlan != null) {
            t.addData("Plan Safe / Creep", "%b / %b",
                    trackingControl.activePlan.isSafe, trackingControl.activePlan.needsCreep);
        }

        if (targetPose != null) {
            t.addData("Stage/Target Pose", "X: %.1f, Y: %.1f", targetPose.x(), targetPose.y());
        } else {
            t.addData("Stage/Target Pose", "No target mapped");
        }

        t.addData("Has Target?", vision.hasTarget());
        t.addData("Object(s) Tx:", vision.getTx());
        t.addData("Object(s) Ty:", vision.getTy());
        t.addData("Object(s) Area:", vision.getArea());
        t.addData("HuskyLens Ready", vision.isHuskyLensReady());
        t.addData("HuskyLens Tag Detected", vision.hasHuskyLensTag());

        HuskyLens.Block[] tags = vision.getHuskyLensTags();
        t.addData("HuskyLens Tag Count", tags.length);
        for (int i = 0; i < tags.length; i++) {
            HuskyLens.Block tag = tags[i];
            t.addData("HuskyLens Tag " + i, "ID=%d x=%d y=%d width=%d height=%d",
                    tag.id, tag.x, tag.y, tag.width, tag.height);
        }

        // --- VISION DIAGNOSTICS ---
        // --- VISION DIAGNOSTICS ---
        t.addData("---", "---");

        List<LLResultTypes.DetectorResult> results = vision.getRawDetectorResults();
        if (results != null && !results.isEmpty()) {
            t.addData("Raw BB Count", results.size());
            for (int i = 0; i < results.size(); i++) {
                LLResultTypes.DetectorResult res = results.get(i);

                // Run a dummy mapping to see the exact numbers without polluting tracking control
                DetectedBall testBall = new DetectedBall(res, follower.pose());

                t.addData("Raw Target " + i, "Class: %s | CamX: %.1f, CamY: %.1f",
                        res.getClassName(), testBall.getCameraX(), testBall.getCameraY());
                t.addData("    -> Mapped To", "FieldX: %.1f, FieldY: %.1f",
                        testBall.getGlobalX(), testBall.getGlobalY());
            }
        }
    }
}