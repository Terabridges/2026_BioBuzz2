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
    // Two Tip Plus's final start-side shot (Side Flower check saw the tags) is this much farther from the end
    // wall than the other start-side shots (team's pick, 2026-12-12). The Garden no-tip shot and Three Tip keep 3 in.
    private static final double SIDE_FLOWER_START_SIDE_SHOT_EXTRA_WALL_GAP_INCHES = 5.0;
    private static final Pose RED_SIDE_WALL_CONTROL = new Pose(18, FieldPoses.ThreeTip.SIDE_FLOWER.y());
    // Garden Hive check spot (2026-12-10): the Side Flower check spot (~33, 43.4: ~25 in. toward the side wall
    // from the audience Cell, ~11.5 in. further from the Hive center) mirrored onto the checked Cell. HuskyLens
    // reads the tags from the side; from the old spot behind the rear Cell (~48.5, 113) it never saw one
    // (12-10 18:26 and 18:41 rlogs), but it did from beside the Hive. The range test read 100% at (31.9, 44.6).
    private static final double GARDEN_HIVE_CHECK_X = MAX_HIVE_CHECK_DISTANCE_FROM_SIDE_WALL;
    /**
     * Where the Garden Hive check looks from. true (default since 2026-12-10): the side spot above; a seen tip
     * then drives on to the opposite-side shot spot. false: the old spot behind the Cell, which is also the
     * opposite-side shot spot (the shot fires right there); no tag = curve back along the side wall. Same wait.
     */
    public static boolean gardenHiveCheckFromSide = true;
    private static final double GARDEN_HIVE_CHECK_AUDIENCE_Y =
            FieldPoses.ThreeTip.SIDE_FLOWER.y() - HIVE_CHECK_END_WALL_SHIFT_INCHES;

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
        return sideFlowerApproach(start, alliance, 0);
    }

    /** extraTowardWallInches moves the end that much closer to the side wall (red frame -x, then rotated). */
    public static Path sideFlowerApproach(Pose start, Alliance alliance, double extraTowardWallInches) {
        Pose flower = FieldPoses.ThreeTip.SIDE_FLOWER;
        Pose end = FieldPoses.forAlliance(
                new Pose(flower.x() - extraTowardWallInches, flower.y(), flower.heading()), alliance);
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

    /**
     * A short straight move at the Flower approach speed, keeping start's heading: the pickup reset move
     * (PickupMovement, Three Tip) out and back. A path, not a hold: the hold moved only 0.1-0.5 in. of 1 in.
     */
    public static Path flowerResetMove(Pose start, Pose end) {
        return Paths.line(start, end).constant(start.heading())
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

    /** Where the Garden check stops to look at the opposite-side Cell (see gardenHiveCheckFromSide). */
    public static Pose gardenHiveCheckPose(Alliance alliance, StartSide startSide) {
        if (!gardenHiveCheckFromSide) return gardenOppositeShotPose(alliance, startSide);
        // Pick the side in the Red frame, then rotate: Blue is Red turned 180 degrees, so its field sides swap
        StartSide redFrameCellSide = (alliance == Alliance.RED ? startSide : startSide.opposite()).opposite();
        double y = redFrameCellSide == StartSide.AUDIENCE ? GARDEN_HIVE_CHECK_AUDIENCE_Y
                : FieldLandmarks.FIELD_SIZE_INCHES - GARDEN_HIVE_CHECK_AUDIENCE_Y;
        return FieldPoses.forAlliance(new Pose(GARDEN_HIVE_CHECK_X, y, TwoTip.REAR_FLOWER_LINEUP.heading()), alliance);
    }

    // How much closer to the opposite-side Cell than the rear Flower line-up the opposite-side Garden shot is,
    // inches (negative = farther). 4 until 2026-12-12, then backed up 5 in. (too close to the Hive).
    private static final double GARDEN_OPPOSITE_SHOT_TOWARD_CELL_INCHES = 4 - 5;

    /**
     * Opposite-side Garden shot after a seen tip: the rear Flower line-up moved
     * GARDEN_OPPOSITE_SHOT_TOWARD_CELL_INCHES along the line to that Cell (now 1 in. away from it).
     */
    public static Pose gardenOppositeShotPose(Alliance alliance, StartSide startSide) {
        return closerToCell(FieldPoses.forAlliance(TwoTip.REAR_FLOWER_LINEUP, alliance),
                alliance, startSide.opposite(), GARDEN_OPPOSITE_SHOT_TOWARD_CELL_INCHES);
    }

    /** Check spot to the opposite-side shot: out along the side first, then across, clear of the Hive frame. */
    public static Path hiveCheckToGardenShot(Pose start, Pose end) {
        return Paths.curve(start, new Pose(start.x(), end.y()), end).linear(start, end);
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

    /**
     * Start-side Garden shot to the rear Flower line-up, turning to face the Flower along the way. Nothing is shot
     * at the line-up on this route, so it doesn't need the shooting heading (and a separate turn) there.
     */
    public static Path toRearFlowerFacingFlower(Pose start, Alliance alliance) {
        return toRearFlowerLineup(start, alliance, FieldPoses.forAlliance(TwoTip.REAR_FLOWER_FACING_WALL, alliance));
    }

    public static Path toRearFlowerLineup(Pose start, Alliance alliance, Pose end) {
        // Keep the curve in the side-wall corridor until it passes the Hive frame.
        return Paths.curve(start, FieldPoses.forAlliance(RED_SIDE_WALL_CONTROL, alliance),
                        FieldPoses.forAlliance(TwoTip.CROSS_FIELD_CONTROL_3, alliance), end)
                .linear(start, end);
    }

    /** Garden check spot back to the start-side shot after no tip, for either check spot. */
    public static Path gardenHiveCheckToStartSideShot(Pose start, Pose autoStart, Alliance alliance) {
        if (gardenHiveCheckFromSide) return hiveCheckToStartSideShot(start, autoStart, alliance);
        // Old spot behind the Cell: curve back out along the side wall, clear of the Hive frame
        Pose end = startSideShotPose(autoStart, alliance);
        return Paths.curve(start, FieldPoses.forAlliance(TwoTip.CROSS_FIELD_CONTROL_3, alliance),
                        FieldPoses.forAlliance(RED_SIDE_WALL_CONTROL, alliance), end)
                .linear(start, end);
    }

    public static Path hiveCheckToStartSideShot(Pose start, Pose autoStart, Alliance alliance) {
        Pose end = startSideShotPose(autoStart, alliance);
        return Paths.line(start, end).linear(start, end);
    }

    /**
     * Two Tip Plus final shot after the Side Flower check saw the start-side tags: the start-side shot
     * moved SIDE_FLOWER_START_SIDE_SHOT_EXTRA_WALL_GAP_INCHES farther from the end wall (toward the Cell).
     */
    public static Path sideFlowerCheckToStartSideShot(Pose start, Pose autoStart, Alliance alliance) {
        Pose end = startSideShotPose(autoStart, alliance,
                START_SIDE_SHOT_WALL_GAP_INCHES + SIDE_FLOWER_START_SIDE_SHOT_EXTRA_WALL_GAP_INCHES);
        return Paths.line(start, end).linear(start, end);
    }

    private static Pose startSideShotPose(Pose autoStart, Alliance alliance) {
        return startSideShotPose(autoStart, alliance, START_SIDE_SHOT_WALL_GAP_INCHES);
    }

    private static Pose startSideShotPose(Pose autoStart, Alliance alliance, double wallGap) {
        double wallDistance = RobotGeometry.robotHalfLength + wallGap;
        double y = alliance == Alliance.RED ? wallDistance : FieldLandmarks.FIELD_SIZE_INCHES - wallDistance;
        return new Pose(autoStart.x(), y, autoStart.heading());
    }
}
