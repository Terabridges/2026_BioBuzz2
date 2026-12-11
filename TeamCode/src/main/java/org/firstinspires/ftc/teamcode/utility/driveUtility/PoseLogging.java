package org.firstinspires.ftc.teamcode.utility.driveUtility;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Pose2d;
import org.psilynx.psikit.core.wpi.math.Rotation2d;

public final class PoseLogging {
    private static final double INCHES_TO_METERS = 0.0254;
    public static void logMainPoseDetails(Robot robot, Follower follower) {
        if (robot == null || robot.outtake == null || robot.outtake.turret == null || robot.vision == null) {
            return;
        }

        Pose followerPose = (follower != null) ? follower.pose() : null;
        Pose2d pinpointFtcPose = null;
        if (followerPose != null) {
            Logger.recordOutput("Pinpoint/X", followerPose.x());
            Logger.recordOutput("Pinpoint/Y", followerPose.y());
            Logger.recordOutput("Pinpoint/HeadingDeg", Math.toDegrees(followerPose.heading()));
            pinpointFtcPose = toPose2dFromPedroInchesAsFtcCenterRotated(followerPose);
            Logger.recordOutput("Localization/Pinpoint/Pose2d", pinpointFtcPose);
        } else {
            Logger.recordOutput("Pinpoint/X", Double.NaN);
            Logger.recordOutput("Pinpoint/Y", Double.NaN);
            Logger.recordOutput("Pinpoint/HeadingDeg", Double.NaN);
            Logger.recordOutput("Pinpoint/TotalHeadingDeg", Double.NaN);
        }

        if (follower != null && follower.velocity() != null) {
            Logger.recordOutput("Pinpoint/VelX", follower.velocity().vx);
            Logger.recordOutput("Pinpoint/VelY", follower.velocity().vy);
        } else {
            Logger.recordOutput("Pinpoint/VelX", Double.NaN);
            Logger.recordOutput("Pinpoint/VelY", Double.NaN);
        }

        Logger.recordOutput("Limelight/HasTarget", robot.vision.hasTarget() ? 1.0 : 0.0);
        Logger.recordOutput("Limelight/TagId", robot.vision.getCurrentTagId());
        Logger.recordOutput("Limelight/Tx", robot.vision.getTx());

        Logger.recordOutput("Localization/Primary/Valid", pinpointFtcPose != null ? 1.0 : 0.0);
        if (pinpointFtcPose != null) {
            Logger.recordOutput("Localization/Primary/Pose2d", pinpointFtcPose);
            Logger.recordOutput("Localization/Primary/Source", "PinpointFTC");
        }

    }

    public static Pose2d toPose2dFromPedroInchesAsFtcCenterRotated(Pose pedroPose) {
        if (pedroPose == null) return null;
        double pedroXIn = pedroPose.x();
        double pedroYIn = pedroPose.y();
        double pedroHeadingRad = pedroPose.heading();

        double ftcXIn = FieldLandmarks.FIELD_CENTER_INCHES - pedroYIn;
        double ftcYIn = pedroXIn - FieldLandmarks.FIELD_CENTER_INCHES;
        double ftcHeadingRad = wrapRad(pedroHeadingRad + (Math.PI * 0.5));

        return new Pose2d(
                ftcXIn * INCHES_TO_METERS,
                ftcYIn * INCHES_TO_METERS,
                Rotation2d.fromRadians(ftcHeadingRad)
        );
    }

    public static double[] toPose2dFromPedroInchesAsFtcCenterRotatedWithoutHeading(Pose pedroPose) {
        if (pedroPose == null) return null;
        double pedroXIn = pedroPose.x();
        double pedroYIn = pedroPose.y();

        double ftcXIn = FieldLandmarks.FIELD_CENTER_INCHES - pedroYIn;
        double ftcYIn = pedroXIn - FieldLandmarks.FIELD_CENTER_INCHES;

        return new double[]{
                ftcXIn * INCHES_TO_METERS,
                ftcYIn * INCHES_TO_METERS,
        };
    }

    private static double wrapRad(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
}
