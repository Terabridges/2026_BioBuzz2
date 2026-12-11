package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine.HiveCheck;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Turret;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.firstinspires.ftc.teamcode.utility.visionUtility.HuskyLensHiveTags;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.ftc.autolog.PsiKitAutoLog;

import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;

/** Steps through paths and observes the Hive checks with the turret-mounted HuskyLens. */
@PsiKitAutoLog(rlogPort = 5802)
@Autonomous(name = "HuskyLens Path Test", group = "Tests")
public final class HuskyLensPathTest extends AutoPathTest {
    private static final String LOG_ROOT = "HuskyLens/";
    private static final double TURRET_TOLERANCE_DEG = 3;

    private AutoConfig config;
    private Turret turret;
    private TurretAim turretAim;
    private StartSide targetSide;
    private HuskyLens camera;
    private String cameraStatus;
    private HiveCheck activeCheck;
    private CheckReadings readings;

    @Override protected void startPathTest(AutoConfig config) {
        this.config = config;
        targetSide = config.startSide;
        activeCheck = null;
        readings = null;
        turretAim = new TurretAim(config.alliance);
        turret = new Turret(hardwareMap);
        turret.init();

        camera = null;
        cameraStatus = "Disabled in auto menu";
        if (config.hiveDetectionEnabled) {
            try {
                HuskyLens device = hardwareMap.tryGet(HuskyLens.class, "huskylens");
                if (device == null) {
                    cameraStatus = "Missing 'huskylens' from hardware config";
                } else if (!device.knock()) {
                    cameraStatus = "HuskyLens did not respond";
                } else {
                    device.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
                    camera = device;
                    cameraStatus = "Ready";
                }
            } catch (RuntimeException failure) {
                cameraStatus = "HuskyLens setup failed";
                RobotLog.ee("HuskyLensPathTest", failure, cameraStatus);
            }
        }
    }

    @Override protected void updatePathTest(Pose pose, AutoRoutine routine) {
        long now = System.nanoTime();
        HiveCheck check = routine.hiveCheck();
        if (check != activeCheck) {
            activeCheck = check;
            readings = null;
            if (check != null) {
                targetSide = check.targetSide(config.startSide);
                readings = new CheckReadings(now, HuskyLensHiveTags.firstLearnedId(config.alliance, targetSide));
            }
        }

        if (routine.isFinished()) {
            Logger.recordOutput(LOG_ROOT + "ActiveCheck", "");
            return;
        }

        TurretAim.Cell cell = targetSide == StartSide.AUDIENCE ? TurretAim.Cell.CLOSE : TurretAim.Cell.FAR;
        turretAim.updateForFixedCell(pose, cell);
        turret.aimAt(turretAim.getTurretAngle());
        turret.update();
        boolean turretNearTarget = turret.isTurretNearTarget(TURRET_TOLERANCE_DEG);
        if (readings != null) {
            if (camera != null) readCamera();
            readings.log(LOG_ROOT + "Checks/" + check.name() + "/", System.nanoTime());
            telemetry.addData("Hive check", check);
            telemetry.addData("Seen learned IDs", readings.firstSeenMs.keySet());
            if (readings.firstTargetSeenMs >= 0) {
                telemetry.addData("First target tag (ms)", "%.1f", readings.firstTargetSeenMs);
            }
        }

        telemetry.addData("HuskyLens", cameraStatus);
        telemetry.addData("Target Cell", "%s / %s", config.alliance.label, targetSide.label);
        telemetry.addData("Turret", turretNearTarget ? "Near target" : "Aligning");
        Logger.recordOutput(LOG_ROOT + "ActiveCheck", check == null ? "" : check.name());
        Logger.recordOutput(LOG_ROOT + "CameraStatus", cameraStatus);
        Logger.recordOutput(LOG_ROOT + "TargetAlliance", config.alliance.name());
        Logger.recordOutput(LOG_ROOT + "TargetSide", targetSide.name());
        Logger.recordOutput(LOG_ROOT + "TurretNearTarget", turretNearTarget);
        turret.logPsiKitData();
    }

    private void readCamera() {
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/HuskyLens")) {
            HuskyLens.Block[] blocks = camera.blocks();
            long readFinishedNs = System.nanoTime();
            int[] ids = Arrays.stream(blocks).filter(Objects::nonNull).mapToInt(tag -> tag.id).distinct().toArray();
            readings.addRead(ids, readFinishedNs);
        } catch (RuntimeException failure) {
            cameraStatus = "HuskyLens read failed";
            camera = null;
            readings.latestIds = new int[0];
            RobotLog.ee("HuskyLensPathTest", failure, cameraStatus);
        }
    }

    @Override protected void stopPathTest() {
        if (turret != null) turret.stop();
        turret = null;
        camera = null;
    }

    static final class CheckReadings {
        final long enteredNs;
        final int firstTargetId;
        final Map<Integer, Double> firstSeenMs = new LinkedHashMap<>();
        int[] latestIds = new int[0];
        int readCount;
        double firstTargetSeenMs = -1;

        CheckReadings(long enteredNs, int firstTargetId) {
            this.enteredNs = enteredNs;
            this.firstTargetId = firstTargetId;
        }

        void addRead(int[] ids, long finishedNs) {
            latestIds = ids;
            readCount++;
            double elapsedMs = elapsedMs(finishedNs);
            for (int id : ids) {
                firstSeenMs.putIfAbsent(id, elapsedMs);
                if (firstTargetSeenMs < 0 && id >= firstTargetId
                        && id < firstTargetId + HuskyLensHiveTags.TAGS_PER_CELL) {
                    firstTargetSeenMs = elapsedMs;
                }
            }
        }

        private double elapsedMs(long now) { return (now - enteredNs) / 1_000_000.0; }

        void log(String prefix, long now) {
            int[] learnedIds = new int[firstSeenMs.size()];
            int[] officialIds = new int[learnedIds.length];
            double[] detectionTimes = new double[learnedIds.length];
            int i = 0;
            for (Map.Entry<Integer, Double> tag : firstSeenMs.entrySet()) {
                int id = tag.getKey();
                learnedIds[i] = id;
                officialIds[i] = HuskyLensHiveTags.officialId(id);
                detectionTimes[i] = tag.getValue();
                i++;
            }
            Logger.recordOutput(prefix + "ElapsedMs", elapsedMs(now));
            Logger.recordOutput(prefix + "ReadCount", readCount);
            Logger.recordOutput(prefix + "LatestLearnedIds", latestIds);
            Logger.recordOutput(prefix + "LearnedIds", learnedIds);
            Logger.recordOutput(prefix + "OfficialIds", officialIds);
            Logger.recordOutput(prefix + "FirstSeenMs", detectionTimes);
            Logger.recordOutput(prefix + "FirstTargetSeenMs", firstTargetSeenMs);
        }
    }
}
