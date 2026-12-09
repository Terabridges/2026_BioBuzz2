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

    public static Path redAudienceStartToSideFlower(Pose start) {
        Pose end = ThreeTip.SIDE_FLOWER;
        return Paths.curve(start, ThreeTip.GARDEN_TO_SIDE_FLOWER_CONTROL, end)
                .heading(Interpolator.piecewise()
                        .until(0.6385, Interpolator.linear(start, start))
                        .until(0.8183, Interpolator.linear(start, end))
                        .until(1.0, Interpolator.linear(end, end)));
    }

    public static Path redAudienceHiveCheckToSideFlowerShot(Pose start) {
        Pose end = ThreeTip.SIDE_FLOWER_TO_SHOOT;
        return Paths.line(start, end).linear(start, end);
    }

    public static Path redAudienceGardenToHiveCheck(Pose start, Pose end) {
        return Paths.line(start, end).linear(start, end);
    }

    public static Path redAudienceShotToGarden(Pose start, boolean fromOppositeSide) {
        Pose end = ThreeTip.GARDEN;
        if (!fromOppositeSide) return Paths.line(start, end).linear(start, end);
        // Stay near the side wall as the route passes the Hive frame.
        return Paths.curve(start, new Pose(18, 102), new Pose(20, 29), end).linear(start, end);
    }
}
