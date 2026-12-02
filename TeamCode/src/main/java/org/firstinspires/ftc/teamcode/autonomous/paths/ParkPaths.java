package org.firstinspires.ftc.teamcode.autonomous.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;

/** Routes to the nearest usable point along the alliance Loading Zone. */
public final class ParkPaths {
    private static final double MIN_DISTANCE_FROM_ZONE_END = 3.5;
    private static final Pose RED_SIDE_FLOWER_CLEARANCE = new Pose(36, 60);
    private static final Pose BLUE_SIDE_FLOWER_CLEARANCE =
            FieldPoses.rotateForOppositeAlliance(RED_SIDE_FLOWER_CLEARANCE);

    private static Path toLoadingZone(Pose start, Pose park, Alliance alliance) {
        boolean fromOppositeEnd = alliance == Alliance.RED
                ? start.y() < FieldLandmarks.FIELD_CENTER_INCHES
                : start.y() > FieldLandmarks.FIELD_CENTER_INCHES;
        if (!fromOppositeEnd) return Paths.line(start, park).linear(start, park);

        // Approach from infield to give the side Flower room on the long crossing.
        Pose control = alliance == Alliance.RED ? RED_SIDE_FLOWER_CLEARANCE : BLUE_SIDE_FLOWER_CLEARANCE;
        return Paths.curve(start, control, park).linear(start, park);
    }

    public static void followFromCurrentPose(Follower follower, Alliance alliance) {
        Pose current = follower.pose();
        Pose center = alliance == Alliance.RED ? FieldPoses.RED_PARK : FieldPoses.BLUE_PARK;
        double maxOffset = FieldLandmarks.LOADING_ZONE_WIDTH_INCHES / 2 - MIN_DISTANCE_FROM_ZONE_END;
        double offset = Math.max(-maxOffset, Math.min(maxOffset, current.y() - center.y()));
        Pose park = new Pose(center.x(), center.y() + offset, center.heading());
        if (current.distance(park) < 1e-6) {
            follower.stop();
        } else {
            follower.follow(toLoadingZone(current, park, alliance));
        }
    }

    private ParkPaths() {}
}
