package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoCatalog;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine.HiveCheck;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.paths.TwoTipPaths;
import org.firstinspires.ftc.teamcode.utility.visionUtility.HuskyLensHiveTags;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;

public class HuskyLensPathTestTest {
    @Test public void blueRearTwoTipPlusDrivesToTheAdjustedCheckPoses() {
        AutoCatalog.Entry route = AutoCatalog.ENTRIES.stream()
                .filter(entry -> entry.config.alliance == Alliance.BLUE && entry.config.startSide == StartSide.REAR)
                .filter(entry -> entry.config.name.equals("Two Tip Plus"))
                .findFirst().orElseThrow(AssertionError::new);
        AtomicBoolean advance = new AtomicBoolean();
        List<Path> paths = new ArrayList<>();
        Follower follower = new Follower(null, mock(Drivetrain.class), null) {
            private Pose pose = route.config.startPose;

            @Override public void follow(Path path) {
                paths.add(path);
                pose = path.endPose();
            }

            @Override public void hold(Pose target) { pose = target; }
            @Override public Pose pose() { return pose; }
            @Override public boolean isBusy() { return false; }
            @Override public double remainingDistance() { return 10; }
            @Override public void stop() {}
        };
        AutoRoutine routine = route.create(new AutoContext(route.config, follower, null, AutoContext.Mode.PATH_TEST,
                advance::get));

        routine.start();
        for (int step = 0; step < 50 && !routine.isFinished(); step++) {
            advance.set(!advance.get());
            routine.update();
        }

        assertEquals(AutoRoutine.Result.SUCCEEDED, routine.result());
        Pose gardenLineup = FieldPoses.forAlliance(FieldPoses.TwoTip.REAR_FLOWER_LINEUP, Alliance.BLUE);
        assertMovedTowardCell(paths.get(1).endPose(), gardenLineup, FieldLandmarks.BLUE_HIVE_AUDIENCE_CELL_UP_AIM, 4);
        Pose sideFlowerCheck = TwoTipPaths.sideFlowerHiveCheckPose(paths.get(4).endPose(), Alliance.BLUE);
        assertMovedTowardCell(paths.get(5).endPose(), sideFlowerCheck, FieldLandmarks.BLUE_HIVE_REAR_CELL_UP_AIM, 2);
        assertEquals(0, paths.get(5).endPose().distance(paths.get(6).get(0)), 1e-6);
    }

    private static void assertMovedTowardCell(Pose adjusted, Pose nominal, Pose cell, double inches) {
        assertEquals(inches, adjusted.distance(nominal), 1e-6);
        assertEquals(nominal.distance(cell) - inches, adjusted.distance(cell), 1e-6);
        assertEquals(nominal.heading(), adjusted.heading(), 1e-6);
    }

    @Test public void recordsFirstReadOfEachIdAndFirstTargetMatchPerCheck() {
        int rearTargetId = HuskyLensHiveTags.firstLearnedId(Alliance.RED,
                HiveCheck.CHECK_GARDEN_HIVE.targetSide(StartSide.AUDIENCE));
        HuskyLensPathTest.CheckReadings garden = new HuskyLensPathTest.CheckReadings(1_000_000_000L, rearTargetId);
        garden.addRead(new int[0], 1_010_000_000L);
        garden.addRead(new int[]{9, 0}, 1_025_000_000L);
        assertEquals(-1, garden.firstTargetSeenMs, 0);
        garden.addRead(new int[]{5, 6, 9}, 1_045_000_000L);
        garden.addRead(new int[]{5}, 1_080_000_000L);

        assertEquals(4, garden.readCount);
        assertEquals(4, garden.firstSeenMs.size());
        assertEquals(25, garden.firstSeenMs.get(9), 0);
        assertEquals(25, garden.firstSeenMs.get(0), 0);
        assertEquals(45, garden.firstSeenMs.get(5), 0);
        assertEquals(45, garden.firstSeenMs.get(6), 0);
        assertEquals(45, garden.firstTargetSeenMs, 0);
        assertArrayEquals(new int[]{5}, garden.latestIds);

        int audienceTargetId = HuskyLensHiveTags.firstLearnedId(Alliance.RED,
                HiveCheck.CHECK_START_SIDE_HIVE.targetSide(StartSide.AUDIENCE));
        HuskyLensPathTest.CheckReadings sideFlower = new HuskyLensPathTest.CheckReadings(5_000_000_000L, audienceTargetId);
        assertTrue(sideFlower.firstSeenMs.isEmpty());
        sideFlower.addRead(new int[]{9}, 5_012_000_000L);
        assertEquals(12, sideFlower.firstSeenMs.get(9), 0);
        assertEquals(12, sideFlower.firstTargetSeenMs, 0);
    }

    @Test public void mapsLearnedIdsToPrintedAprilTagIds() {
        assertEquals(-1, HuskyLensHiveTags.officialId(0));
        assertEquals(42, HuskyLensHiveTags.officialId(1));
        assertEquals(45, HuskyLensHiveTags.officialId(4));
        assertEquals(30, HuskyLensHiveTags.officialId(5));
        assertEquals(41, HuskyLensHiveTags.officialId(16));
        assertEquals(-1, HuskyLensHiveTags.officialId(17));
    }
}
