package org.firstinspires.ftc.teamcode.opmodes.tests;

import android.annotation.SuppressLint;

import androidx.annotation.Nullable;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.control.Control;
import org.firstinspires.ftc.teamcode.control.drive.DriveHoldTestControl;
import org.firstinspires.ftc.teamcode.control.intake.IntakeControl;
import org.firstinspires.ftc.teamcode.control.vision.VisionControl;
import org.firstinspires.ftc.teamcode.pedro.FollowerManager;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.drive.PedroDrive;
import org.firstinspires.ftc.teamcode.utility.driveUtility.PoseLogging;
import org.firstinspires.ftc.teamcode.utility.visionUtility.TrackingControl;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

@TeleOp(name = "Vision Tracking Test", group = "Test")
public class VisionTrackingOpmode extends OpMode {
    Follower follower;
    FollowerManager followerManager;
    Robot robot;
    private JoinedTelemetry joinedTelemetry;

    VisionControl visionControl;
    IntakeControl intakeControl;
    DriveHoldTestControl driveControl;
    List<Control> controls;

    public ElapsedTime telemetryTimer;

    @Override
    public void init() {
        followerManager = FollowerManager.forTeleOp(hardwareMap);
        follower = followerManager.follower();
        Scheduler.reset();
        robot = new Robot(hardwareMap, telemetry);
        robot.vision.setHuskyLensEnabled(false);

        TrackingControl.initialize(robot, followerManager);
        TrackingControl.getInstance().setGameState(false, Alliance.RED);
        TrackingControl.getInstance().clearAll();

        visionControl = new VisionControl(robot.vision, follower, gamepad1, gamepad2);
        intakeControl = new IntakeControl(robot.intake, gamepad1);
        driveControl = new DriveHoldTestControl(new PedroDrive(follower), gamepad1);

        controls = new ArrayList<>(Arrays.asList(visionControl, intakeControl, driveControl));
        if (!followerManager.resumedFromAuto()) {
            follower.setPose(new Pose(8.262, 8.309, Math.toRadians(0)));
        }

        joinedTelemetry = new JoinedTelemetry(
                PanelsTelemetry.INSTANCE.getFtcTelemetry(),
                telemetry
        );
        telemetryTimer = new ElapsedTime();
    }

    @Override
    public void init_loop() {
        followerManager.update();
        telemetry.addData("Localization", followerManager.resumedFromAuto() ? "From autonomous" : "Fresh follower");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.toInit();
        followerManager.startManual();
        telemetryTimer.reset();
    }

    @Override
    public void loop() {
        followerManager.update();
        Scheduler.execute();

        // This updates all subsystems (including pulling the raw Limelight frame)
        robot.update();

        // This updates your controls (which will now handle pushing the vision data)
        controlsUpdate();

        TrackingControl.getInstance().updatePreview();

        controlsTelemetryUpdate();
        logPsiKitData();
        robot.logPsiKitData();
    }

    @Override
    public void stop() {
        try {
            if (robot != null) robot.stop();
        } finally {
            if (followerManager != null) followerManager.stop();
        }
    }

    public void logPsiKitData() {
        PoseLogging.logMainPoseDetails(robot, follower);
    }

    public void controlsUpdate() {
        for (Control c : controls) {
            c.update();
        }
    }

    @SuppressLint("DefaultLocale")
    public void controlsTelemetryUpdate() {
        if (telemetryTimer.milliseconds() > 200) {
            Pose targetPose = getTargetPose();

            // 3. Log the distance and pose
            if (targetPose != null) {
                double distance = Math.hypot(follower.pose().x() - targetPose.x(), follower.pose().y() - targetPose.y());

                // Format the output so it's easy to read on the FTC Dashboard/Driver Station
                joinedTelemetry.addData("Dist", String.format("%.2f in", distance));
                joinedTelemetry.addData("Target Pose", String.format("(%.2f, %.2f, %.0f°)",
                        targetPose.x(), targetPose.y(), Math.toDegrees(targetPose.heading())));
            } else {
                joinedTelemetry.addData("Dist", "No target visible");
                joinedTelemetry.addData("Target Pose", "null");
            }

//            for (Control c : controls) {
//                c.addTelemetry(joinedTelemetry);
//            }
            visionControl.addTelemetry(joinedTelemetry);
            joinedTelemetry.update();
            telemetryTimer.reset();
        }
    }

    @Nullable
    private static Pose getTargetPose() {
        Pose targetPose = null;

        // 1. Get the live target from Weaver's preview sequence
        List<Pose> preview = TrackingControl.getInstance().getPreviewSequence();
        if (preview != null && !preview.isEmpty()) {
            targetPose = preview.get(0);
        }
        // 2. Fallback: if actively auto-fetching, grab it from the active plan
        else if (TrackingControl.getInstance().activePlan != null) {
            targetPose = TrackingControl.getInstance().activePlan.stagePose;
        }
        return targetPose;
    }
}