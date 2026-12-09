package org.firstinspires.ftc.teamcode.autonomous.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import java.util.function.UnaryOperator;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses.TwoTip;
import org.firstinspires.ftc.teamcode.config.RobotGeometry;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Driving legs for both Two Tip routes, defined from Red reference poses. */
public final class TwoTipPaths {
    private static final double FLOWER_APPROACH_MAX_SPEED = 0.3;
    private static final double FLOWER_BACKUP_INCHES = 2.0;
    private static final double HIVE_CHECK_BACKUP_INCHES = 18.0;
    private static final double MAX_HIVE_CHECK_DISTANCE_FROM_SIDE_WALL = 33.0;
    private static final double HIVE_CHECK_END_WALL_SHIFT_INCHES = 3.0;
    private static final double START_SIDE_SHOT_WALL_GAP_INCHES = 3.0;
    private static final Pose RED_SIDE_WALL_CONTROL = new Pose(18, FieldPoses.ThreeTip.SIDE_FLOWER.y());

    // --- Close Paths ---
    public final Path startToGarden;
    public final Path rearFlowerApproach;

    // --- Far Paths ---
    public final Path farPreloadToRearFlower;

    public TwoTipPaths(Pose startPose, Alliance alliance) {
        UnaryOperator<Pose> point = redPose -> FieldPoses.forAlliance(redPose, alliance);
        // Close Routine
        startToGarden = buildStartToGarden(startPose, point);

        rearFlowerApproach = Paths.line(point.apply(TwoTip.REAR_FLOWER_FACING_WALL), point.apply(TwoTip.REAR_FLOWER_INTAKE))
                .constant(point.apply(TwoTip.REAR_FLOWER_INTAKE))
                .with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_APPROACH_MAX_SPEED));

        // Far Routine
        farPreloadToRearFlower = Paths.curve(startPose, point.apply(TwoTip.FAR_PRELOAD_TO_REAR_FLOWER_CONTROL), point.apply(TwoTip.FAR_PRELOAD_TO_REAR_FLOWER))
                .heading(Interpolator.piecewise()
                        .until(0.7211, Interpolator.linear(point.apply(TwoTip.FAR_SEGMENT_1_START), point.apply(TwoTip.FAR_SEGMENT_1_END)))
                        .until(1.0, Interpolator.linear(point.apply(TwoTip.FAR_SEGMENT_2_START), point.apply(TwoTip.FAR_SEGMENT_2_END))));
    }

    static Path buildStartToGarden(Pose startPose, UnaryOperator<Pose> point) {
        return Paths.curve(startPose, point.apply(TwoTip.GARDEN_CONTROL), point.apply(TwoTip.GARDEN))
                .linear(startPose, point.apply(TwoTip.GARDEN));
    }

    public static Pose sideFlowerLineup(Alliance alliance) {
        Pose flower = FieldPoses.ThreeTip.SIDE_FLOWER;
        return FieldPoses.forAlliance(new Pose(26, flower.y(), flower.heading()), alliance);
    }

    public static Path rearFlowerToSideFlowerLineup(Pose start, Alliance alliance) {
        Pose end = sideFlowerLineup(alliance);
        return Paths.curve(start, FieldPoses.forAlliance(TwoTip.CROSS_FIELD_CONTROL_3, alliance),
                        FieldPoses.forAlliance(TwoTip.SIDE_FLOWER_TRANSIT_CONTROL, alliance), end)
                .linear(start, end);
    }

    public static Path sideFlowerApproach(Pose start, Alliance alliance) {
        Pose end = FieldPoses.forAlliance(FieldPoses.ThreeTip.SIDE_FLOWER, alliance);
        return Paths.line(start, end).constant(end)
                .with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_APPROACH_MAX_SPEED));
    }

    public static Path backUpForFlowerShot(Pose start) {
        double heading = start.heading();
        Pose end = new Pose(start.x() - FLOWER_BACKUP_INCHES * Math.cos(heading),
                start.y() - FLOWER_BACKUP_INCHES * Math.sin(heading), heading);
        return Paths.line(start, end).constant(heading)
                .with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_APPROACH_MAX_SPEED));
    }

    public static Pose sideFlowerHiveCheckPose(Pose intakeStop, Alliance alliance) {
        double direction = alliance == Alliance.RED ? 1.0 : -1.0;
        double wallDistance = alliance == Alliance.RED ? intakeStop.x() : FieldLandmarks.FIELD_SIZE_INCHES - intakeStop.x();
        // An early stall can leave the robot well short of the Flower. Cap the retreat inside the side-wall lane.
        double backup = Math.max(0, Math.min(HIVE_CHECK_BACKUP_INCHES,
                MAX_HIVE_CHECK_DISTANCE_FROM_SIDE_WALL - wallDistance));
        return new Pose(intakeStop.x() + direction * backup,
                intakeStop.y() - direction * HIVE_CHECK_END_WALL_SHIFT_INCHES, intakeStop.heading());
    }

    public static Pose gardenHiveCheckPose(Alliance alliance, StartSide startSide) {
        return closerToCell(FieldPoses.forAlliance(TwoTip.REAR_FLOWER_LINEUP, alliance),
                alliance, startSide.opposite(), 4);
    }

    public static Pose startingSideHiveCheckPose(Pose nominalPose, Alliance alliance, StartSide startSide) {
        return closerToCell(nominalPose, alliance, startSide, 2);
    }

    private static Pose closerToCell(Pose nominalPose, Alliance alliance, StartSide side, double offset) {
        Pose redCell = side == StartSide.AUDIENCE ? FieldLandmarks.RED_HIVE_AUDIENCE_CELL_UP_AIM
                : FieldLandmarks.RED_HIVE_REAR_CELL_UP_AIM;
        double cellX = alliance == Alliance.RED ? redCell.x() : FieldLandmarks.FIELD_SIZE_INCHES - redCell.x();
        double dx = cellX - nominalPose.x();
        double dy = redCell.y() - nominalPose.y();
        double scale = offset / Math.hypot(dx, dy);
        return new Pose(nominalPose.x() + dx * scale, nominalPose.y() + dy * scale, nominalPose.heading());
    }

    public static Path gardenToHiveCheck(Pose start, Pose end) {
        return Paths.line(start, end).linear(start, end);
    }

    public static Path sideFlowerToHiveCheck(Pose start, Pose end) {
        return Paths.line(start, end).constant(end);
    }

    public static Path toRearFlowerLineup(Pose start, Alliance alliance) {
        return toRearFlowerLineup(start, alliance, FieldPoses.forAlliance(TwoTip.REAR_FLOWER_LINEUP, alliance));
    }

    public static Path toRearFlowerLineup(Pose start, Alliance alliance, Pose end) {
        // Keep the curve in the side-wall corridor until it passes the Hive frame.
        return Paths.curve(start, FieldPoses.forAlliance(RED_SIDE_WALL_CONTROL, alliance),
                        FieldPoses.forAlliance(TwoTip.CROSS_FIELD_CONTROL_3, alliance), end)
                .linear(start, end);
    }

    public static Path rearFlowerLineupToStartSideShot(Pose start, Pose autoStart, Alliance alliance) {
        Pose end = startSideShotPose(autoStart, alliance);
        return Paths.curve(start, FieldPoses.forAlliance(TwoTip.CROSS_FIELD_CONTROL_3, alliance),
                        FieldPoses.forAlliance(RED_SIDE_WALL_CONTROL, alliance), end)
                .linear(start, end);
    }

    public static Path hiveCheckToStartSideShot(Pose start, Pose autoStart, Alliance alliance) {
        Pose end = startSideShotPose(autoStart, alliance);
        return Paths.line(start, end).linear(start, end);
    }

    private static Pose startSideShotPose(Pose autoStart, Alliance alliance) {
        double wallDistance = RobotGeometry.robotHalfLength + START_SIDE_SHOT_WALL_GAP_INCHES;
        double y = alliance == Alliance.RED ? wallDistance : FieldLandmarks.FIELD_SIZE_INCHES - wallDistance;
        return new Pose(autoStart.x(), y, autoStart.heading());
    }
}
