package org.firstinspires.ftc.teamcode.control.vision;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.hardware.dfrobot.HuskyLens;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.Control;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;
import org.firstinspires.ftc.teamcode.utility.visionUtility.TrackingControl;

/** Shared vision telemetry. Dataset capture belongs to VisionSnapshotCollector. */
public class VisionControl implements Control {
    Vision vision;
    Gamepad gp1;
    Gamepad gp2;
    EdgeDetector driveToPose;
    TrackingControl trackingControl;

    public VisionControl(Vision vision, Gamepad gp1, Gamepad gp2)
    {
        this.vision = vision;
        this.gp1 = gp1;
        this.gp2 = gp2;

        trackingControl = TrackingControl.getInstance();
        driveToPose = new EdgeDetector(trackingControl::startFetching);
    }


    @Override
    public void update() {
        driveToPose.update(gp1.start);

        boolean driverIntervention = Math.abs(gp1.left_stick_y) > 0.1 ||
                Math.abs(gp1.left_stick_x) > 0.1 ||
                Math.abs(gp1.right_stick_x) > 0.1;

        if (trackingControl.isAutoFetching()) {
            if (driverIntervention) {
                trackingControl.cancelFetching();
            } else {
                trackingControl.update();
            }
        }
    }

    @Override
    public void addTelemetry(Telemetry t) {
        t.addData("Auto Fetching?", trackingControl.isAutoFetching());
        t.addData("Target Pose:", vision.getBestClusterPose(trackingControl.followerManager.follower().pose()));

        double[] pixels = vision.getBestClusterPixels(trackingControl.followerManager.follower().pose());
        t.addData("Target Camera X (px):", pixels[0]);
        t.addData("Target Camera Y (px):", pixels[1]);

        t.addData("Has Target?", vision.hasTarget());
        t.addData("Object(s) Tx:", vision.getTx());
        t.addData("Objects(s) Ty: ", vision.getTy());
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
    }
}