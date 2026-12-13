package org.firstinspires.ftc.teamcode.autonomous.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import java.util.function.UnaryOperator;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses.ThreeTip;

/** Driving legs for the Three Tip route (contains both Close and Far variations). */
public final class ThreeTipPaths {

    // --- Close Paths ---
    public final Path closeStartToGarden;
    public final Path closeGardenToSideFlower;
    public final Path closeSideFlowerToShoot;

    // --- Far Paths ---
    public final Path farStartToRearFlower;
    public final Path farRearFlowerToGarden;
    public final Path farGardenToSideFlower;
    public final Path farSideFlowerToShoot;

    public ThreeTipPaths(Pose startPose, Alliance alliance) {
        UnaryOperator<Pose> point = redPose -> FieldPoses.forAlliance(redPose, alliance);
        // ---------- CLOSE ROUTE PATHS -------------
        closeStartToGarden = TwoTipPaths.buildStartToGarden(startPose, point);

        closeGardenToSideFlower = Paths.curve(point.apply(ThreeTip.GARDEN), point.apply(ThreeTip.GARDEN_TO_SIDE_FLOWER_CONTROL), point.apply(ThreeTip.SIDE_FLOWER))
                .heading(Interpolator.piecewise()
                        .until(0.6385, Interpolator.linear(point.apply(ThreeTip.FLOWER_SEGMENT_1_START), point.apply(ThreeTip.FLOWER_SEGMENT_1_END)))
                        .until(0.8183, Interpolator.linear(point.apply(ThreeTip.FLOWER_SEGMENT_2_START), point.apply(ThreeTip.FLOWER_SEGMENT_2_END)))
                        .until(1.0, Interpolator.linear(point.apply(ThreeTip.FLOWER_SEGMENT_3_START), point.apply(ThreeTip.FLOWER_SEGMENT_3_END))));

        closeSideFlowerToShoot = Paths.line(point.apply(ThreeTip.SIDE_FLOWER), point.apply(ThreeTip.SIDE_FLOWER_TO_SHOOT))
                .constant(point.apply(ThreeTip.SIDE_FLOWER_TO_SHOOT));

        // ----------- FAR ROUTE PATHS --------------
        farStartToRearFlower = Paths.curve(startPose, point.apply(ThreeTip.FAR_PRELOAD_TO_REAR_FLOWER_CONTROL), point.apply(ThreeTip.FAR_PRELOAD_TO_REAR_FLOWER))
                .heading(Interpolator.piecewise()
                        .until(0.7211, Interpolator.linear(point.apply(ThreeTip.FAR_PRELOAD_SEG1_START), point.apply(ThreeTip.FAR_PRELOAD_SEG1_END)))
                        .until(1.0, Interpolator.linear(point.apply(ThreeTip.FAR_PRELOAD_SEG2_START), point.apply(ThreeTip.FAR_PRELOAD_SEG2_END))));

        farRearFlowerToGarden = Paths.line(point.apply(ThreeTip.FAR_PRELOAD_TO_REAR_FLOWER), point.apply(ThreeTip.FAR_REAR_FLOWER_TO_GARDEN))
                .heading(Interpolator.piecewise()
                        .until(0.2569, Interpolator.linear(point.apply(ThreeTip.FAR_GARDEN_SEG1_START), point.apply(ThreeTip.FAR_GARDEN_SEG1_END)))
                        .until(0.6789, Interpolator.linear(point.apply(ThreeTip.FAR_GARDEN_SEG2_START), point.apply(ThreeTip.FAR_GARDEN_SEG2_END)))
                        .until(1.0, Interpolator.linear(point.apply(ThreeTip.FAR_GARDEN_SEG3_START), point.apply(ThreeTip.FAR_GARDEN_SEG3_END))));

        farGardenToSideFlower = Paths.curve(point.apply(ThreeTip.FAR_REAR_FLOWER_TO_GARDEN), point.apply(ThreeTip.FAR_GARDEN_TO_SIDE_FLOWER_CONTROL), point.apply(ThreeTip.FAR_SIDE_FLOWER))
                .heading(Interpolator.piecewise()
                        .until(0.2514, Interpolator.linear(point.apply(ThreeTip.FAR_SIDE_FLOWER_SEG1_START), point.apply(ThreeTip.FAR_SIDE_FLOWER_SEG1_END)))
                        .until(0.6257, Interpolator.linear(point.apply(ThreeTip.FAR_SIDE_FLOWER_SEG2_START), point.apply(ThreeTip.FAR_SIDE_FLOWER_SEG2_END)))
                        .until(1.0, Interpolator.linear(point.apply(ThreeTip.FAR_SIDE_FLOWER_SEG3_START), point.apply(ThreeTip.FAR_SIDE_FLOWER_SEG3_END))));

        farSideFlowerToShoot = Paths.line(point.apply(ThreeTip.FAR_SIDE_FLOWER), point.apply(ThreeTip.FAR_SIDE_FLOWER_TO_SHOOT))
                .constant(point.apply(ThreeTip.FAR_SIDE_FLOWER_TO_SHOOT));
    }

    // "redAudience" paths: the Red audience route, rotated for Blue's rear start (its mirror)
    /** Start to Two Tip Plus's side Flower line-up, ramp up (lowering it at the start hit the wall, 2026-12-10). */
    public static Path redAudienceStartToSideFlowerLineup(Pose start, Alliance alliance) {
        Pose end = TwoTipPaths.sideFlowerLineup(alliance);
        return Paths.curve(start, FieldPoses.forAlliance(ThreeTip.GARDEN_TO_SIDE_FLOWER_CONTROL, alliance), end)
                .heading(Interpolator.piecewise()
                        .until(0.6385, Interpolator.linear(start, start))
                        .until(0.8183, Interpolator.linear(start, end))
                        .until(1.0, Interpolator.linear(end, end)));
    }


    /**
     * Three Tip's Garden ends this much closer to the side wall than Two Tip Plus's (2026-12-10). Late in the
     * auto the robot stopped ~2 in. farther from the side wall (odometry x 8.2-8.8 vs 6.4-6.7) and missed the
     * corner ball in both logged runs. 0 = Two Tip Plus's Garden pose.
     */
    public static double gardenExtraTowardSideWallInches = 2.0;

    /**
     * Three Tip's Side Flower intake end (audience-start route, TwoTipPaths.sideFlowerApproach) is this much closer
     * to the side wall than Two Tip Plus's (team's pick, 2026-12-12). 0 = Two Tip Plus's.
     */
    public static double sideFlowerExtraTowardWallInches = 0.5;

    /**
     * Start-side shot spot to the Garden: Two Tip Plus's start-to-Garden curve into the corner (it was a straight
     * line until 2026-12-10), ending gardenExtraTowardSideWallInches deeper toward the side wall.
     */
    public static Path redAudienceShotToGarden(Pose start, Alliance alliance) {
        Pose end = FieldPoses.forAlliance(redAudienceGarden(), alliance);
        return Paths.curve(start, FieldPoses.forAlliance(FieldPoses.TwoTip.GARDEN_CONTROL, alliance), end)
                .linear(start, end);
    }

    /** Red-frame Garden end for Three Tip's Hive-check route. */
    public static Pose redAudienceGarden() {
        Pose garden = ThreeTip.GARDEN;
        return new Pose(garden.x() - gardenExtraTowardSideWallInches, garden.y(), garden.heading());
    }
}
