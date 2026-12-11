package org.firstinspires.ftc.teamcode.autonomous.paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.config.RobotGeometry;

/**
 * Shared robot-center starting poses and path waypoints. Positions use inches
 * in the Pedro coordinate frame described in {@link FieldLandmarks}.
 * Headings are radians, counterclockwise from +X.
 */
public final class FieldPoses {
    /** Robot-center distance from the wall at the tested Two Tip Plus side Flower intake pose. */
    public static final double FLOWER_INTAKE_WALL_DISTANCE_INCHES = 12.8843;

    public static final Pose RED_AUDIENCE_START = new Pose(
            FieldLandmarks.tileSeam(1) + RobotGeometry.robotHalfWidth,
            RobotGeometry.robotHalfLength + RobotGeometry.wall, Math.toRadians(270));

    public static final Pose RED_REAR_START = new Pose(
            FieldLandmarks.FIELD_CENTER_INCHES - RobotGeometry.robotHalfWidth,
            FieldLandmarks.FIELD_SIZE_INCHES - RobotGeometry.robotHalfLength - RobotGeometry.wall,
            Math.toRadians(90));

    public static final Pose BLUE_AUDIENCE_START = rotateForOppositeAlliance(RED_REAR_START);
    public static final Pose BLUE_REAR_START = rotateForOppositeAlliance(RED_AUDIENCE_START);

    public static final Pose RED_PARK = new Pose(
            FieldLandmarks.LOADING_ZONE_DEPTH_INCHES + 1.0,
            FieldLandmarks.RED_LOADING_ZONE_CENTER.y(), Math.PI / 2);
    public static final Pose BLUE_PARK = rotateForOppositeAlliance(RED_PARK);

    public static final Pose AUDIENCE_LEFT_CORNER_START = new Pose(
            RobotGeometry.robotHalfWidth, RobotGeometry.robotHalfLength, Math.toRadians(90));

    public static Pose rotateForOppositeAlliance(Pose pose) {
        return new Pose(FieldLandmarks.FIELD_SIZE_INCHES - pose.x(),
                FieldLandmarks.FIELD_SIZE_INCHES - pose.y(), pose.heading() + Math.PI);
    }

    public static Pose forAlliance(Pose redPose, Alliance alliance) {
        return alliance == Alliance.RED ? redPose : rotateForOppositeAlliance(redPose);
    }

    public static Pose allianceCorner(Alliance alliance, boolean far) {
        double x = alliance == Alliance.RED
                ? RobotGeometry.robotHalfWidth + RobotGeometry.wall
                : FieldLandmarks.FIELD_SIZE_INCHES - RobotGeometry.robotHalfWidth - RobotGeometry.wall;
        double y = far
                ? FieldLandmarks.FIELD_SIZE_INCHES - RobotGeometry.robotHalfLength - RobotGeometry.wall
                : RobotGeometry.robotHalfLength + RobotGeometry.wall;
        return new Pose(x, y, Math.toRadians(far ? -90 : 90));
    }

    /** Red Audience Two Tip waypoints and curve control points. */
    public static final class TwoTip {
        private static final PoseFactory DEGREES = PoseFactory.degrees();
        private static final Pose REAR_FLOWER_ANCHOR = FieldLandmarks.FLOWER_REAR_LEFT_WALL_ANCHOR;

        // --- Close Points ---
        // Garden intake: x 6.5 since 2026-12-10 (was 8.5), 2 in. closer to the side wall (x = 0).
        // y 8.6 since 2026-12-10 (was 8.0), so the target is only ~0.6 in. past the Garden wall: the
        // front touches at y ~9.19 (robotHalfLength 8.19 + 1 in. wall). The robot still pushes into the wall and
        // StallProtectedPathAction stops the drive once it makes no progress for 0.35 s. The far-route Garden
        // poses below use the same point.
        public static final Pose GARDEN = DEGREES.of(6.5, 8.6, 270);
        public static final Pose GARDEN_CONTROL = DEGREES.of(19.5, 21.0007, 0);
        public static final Pose CROSS_FIELD_CONTROL_3 = DEGREES.of(20.5, 103, 0);

        // Distances from the rear wall to the robot center along the Flower centerline.
        public static final Pose REAR_FLOWER_LINEUP = DEGREES.of(
                REAR_FLOWER_ANCHOR.x(), REAR_FLOWER_ANCHOR.y() - 25.0, -159.3045);
        public static final Pose REAR_FLOWER_FACING_WALL = REAR_FLOWER_LINEUP.withHeading(Math.PI / 2);
        public static final Pose REAR_FLOWER_INTAKE = DEGREES.of(
                REAR_FLOWER_ANCHOR.x(), REAR_FLOWER_ANCHOR.y() - FLOWER_INTAKE_WALL_DISTANCE_INCHES, 90);
        public static final Pose SIDE_FLOWER_TRANSIT_CONTROL =
                new Pose(32, FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR.y());

        // --- Far Points ---
        public static final Pose FAR_PRELOAD_TO_REAR_FLOWER = DEGREES.of(
                46.4991, REAR_FLOWER_INTAKE.y(), 90);
        public static final Pose FAR_PRELOAD_TO_REAR_FLOWER_CONTROL = DEGREES.of(46.5753, 102.6211, 0);

        public static final Pose FAR_SEGMENT_1_START = FAR_PRELOAD_TO_REAR_FLOWER.withHeading(Math.toRadians(270));
        public static final Pose FAR_SEGMENT_1_END = FAR_PRELOAD_TO_REAR_FLOWER;

        public static final Pose FAR_SEGMENT_2_START = FAR_PRELOAD_TO_REAR_FLOWER;
        public static final Pose FAR_SEGMENT_2_END = FAR_PRELOAD_TO_REAR_FLOWER;


        private TwoTip() {}
    }

    /** Three Tip waypoints, styled to match TwoTip conventions. */
    public static final class ThreeTip {
        private static final PoseFactory DEGREES = PoseFactory.degrees();
        private static final Pose AUDIENCE_FLOWER_ANCHOR = FieldLandmarks.FLOWER_AUDIENCE_RIGHT_WALL_ANCHOR;
        private static final Pose PARK_FLOWER_ANCHOR = FieldLandmarks.FLOWER_PARK_LEFT_WALL_ANCHOR;
        private static final Pose REAR_FLOWER_ANCHOR = FieldLandmarks.FLOWER_REAR_LEFT_WALL_ANCHOR;


        // ==========================================
        // ---------- CLOSE POSES (Audience) --------
        // ==========================================
        public static final Pose PARK_FLOWER_LINEUP = DEGREES.of(
                PARK_FLOWER_ANCHOR.x() + 16.125, PARK_FLOWER_ANCHOR.y() - 25.0, 180);
        public static final Pose PARK_FLOWER_FACING_WALL = PARK_FLOWER_LINEUP.withHeading(Math.PI);
        public static final Pose REAR_FLOWER_LINEUP = DEGREES.of(
                REAR_FLOWER_ANCHOR.x(), REAR_FLOWER_ANCHOR.y() - 25.0, -159.3045);
        public static final Pose REAR_FLOWER_FACING_WALL = REAR_FLOWER_LINEUP.withHeading(Math.PI / 2);

        public static final Pose GARDEN = TwoTip.GARDEN;

        public static final Pose GARDEN_TO_SIDE_FLOWER_CONTROL = DEGREES.of(45.0348, 49.113, 0);
        public static final Pose SIDE_FLOWER = DEGREES.of(
                PARK_FLOWER_ANCHOR.x() + FLOWER_INTAKE_WALL_DISTANCE_INCHES, 46.4092, 180);

        public static final Pose FLOWER_SEGMENT_1_START = SIDE_FLOWER.withHeading(Math.toRadians(270));
        public static final Pose FLOWER_SEGMENT_1_END = FLOWER_SEGMENT_1_START;
        public static final Pose FLOWER_SEGMENT_2_START = SIDE_FLOWER.withHeading(Math.toRadians(-90));
        public static final Pose FLOWER_SEGMENT_2_END = SIDE_FLOWER;
        public static final Pose FLOWER_SEGMENT_3_START = SIDE_FLOWER;
        public static final Pose FLOWER_SEGMENT_3_END = SIDE_FLOWER;

        public static final Pose SIDE_FLOWER_TO_SHOOT = DEGREES.of(39.9462, 17.3904, 180);

        // ==========================================
        // -------------- FAR POSES (Rear) ----------
        // ==========================================

        public static final Pose FAR_PRELOAD_TO_REAR_FLOWER = TwoTip.FAR_PRELOAD_TO_REAR_FLOWER;
        public static final Pose FAR_PRELOAD_TO_REAR_FLOWER_CONTROL = TwoTip.FAR_PRELOAD_TO_REAR_FLOWER_CONTROL;
        public static final Pose FAR_PRELOAD_SEG1_START = FAR_PRELOAD_TO_REAR_FLOWER;
        public static final Pose FAR_PRELOAD_SEG1_END = FAR_PRELOAD_TO_REAR_FLOWER;
        public static final Pose FAR_PRELOAD_SEG2_START = FAR_PRELOAD_TO_REAR_FLOWER;
        public static final Pose FAR_PRELOAD_SEG2_END = FAR_PRELOAD_TO_REAR_FLOWER;

        // Note: Using visualizer's exact -90 to 270 bounds to ensure Pedro heading interpolates correctly
        public static final Pose FAR_REAR_FLOWER_TO_GARDEN = DEGREES.of(6.5, 8.6, -90);
        public static final Pose FAR_GARDEN_SEG1_START = DEGREES.of(6.5, 8.6, 90);
        public static final Pose FAR_GARDEN_SEG1_END = DEGREES.of(6.5, 8.6, 90);
        public static final Pose FAR_GARDEN_SEG2_START = DEGREES.of(6.5, 8.6, 90);
        public static final Pose FAR_GARDEN_SEG2_END = DEGREES.of(6.5, 8.6, 270);
        public static final Pose FAR_GARDEN_SEG3_START = DEGREES.of(6.5, 8.6, -90);
        public static final Pose FAR_GARDEN_SEG3_END = DEGREES.of(6.5, 8.6, 270);

        public static final Pose FAR_GARDEN_TO_SIDE_FLOWER_CONTROL = DEGREES.of(65.1152, 47.7503, 0);
        public static final Pose FAR_SIDE_FLOWER = DEGREES.of(SIDE_FLOWER.x(), 47.1188, 180);

        public static final Pose FAR_SIDE_FLOWER_SEG1_START = FAR_SIDE_FLOWER.withHeading(Math.toRadians(270));
        public static final Pose FAR_SIDE_FLOWER_SEG1_END = FAR_SIDE_FLOWER_SEG1_START;
        public static final Pose FAR_SIDE_FLOWER_SEG2_START = FAR_SIDE_FLOWER_SEG1_START;
        public static final Pose FAR_SIDE_FLOWER_SEG2_END = FAR_SIDE_FLOWER;
        public static final Pose FAR_SIDE_FLOWER_SEG3_START = FAR_SIDE_FLOWER;
        public static final Pose FAR_SIDE_FLOWER_SEG3_END = FAR_SIDE_FLOWER;

        public static final Pose FAR_SIDE_FLOWER_TO_SHOOT = DEGREES.of(37.8136, 23.7782, 180);


        public static final Pose AUDIENCE_FLOWER_LINEUP = DEGREES.of(
                AUDIENCE_FLOWER_ANCHOR.x(), AUDIENCE_FLOWER_ANCHOR.y() + 25.0, 180);
        public static final Pose AUDIENCE_FLOWER_FACING_WALL = AUDIENCE_FLOWER_LINEUP.withHeading(Math.toRadians(270));
        public static final Pose AUDIENCE_FLOWER_INTAKE = DEGREES.of(
                AUDIENCE_FLOWER_ANCHOR.x(), AUDIENCE_FLOWER_ANCHOR.y() + FLOWER_INTAKE_WALL_DISTANCE_INCHES, 270);

        private ThreeTip() {}
    }

    private FieldPoses() {}
}
