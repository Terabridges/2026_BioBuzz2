package org.firstinspires.ftc.teamcode.opmodes.tests;

import android.util.AtomicFile;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.StringJoiner;
import java.util.TreeSet;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.control.drive.DriveControl;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveManager;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Turret;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.TurretAim;
import org.firstinspires.ftc.teamcode.utility.visionUtility.HuskyLensHiveTags;

/** Drives with Pedro localization and records stationary samples of learned BIOBUZZ Hive tags. */
@Disabled
@TeleOp(name = "HuskyLens Range Test", group = "Tests")
public final class HuskyLensRangeTest extends OpMode {
    private static final long READ_INTERVAL_NS = 100_000_000L;
    private static final long CAPTURE_NS = 1_000_000_000L;
    private static final long TELEMETRY_INTERVAL_NS = 200_000_000L;
    private static final double MAX_SAMPLE_DRIFT_IN = 0.5;
    private static final double MAX_SAMPLE_TURN_RAD = Math.toRadians(3);
    private static final double TURRET_LOCK_TOLERANCE_DEG = 3.0;
    private static final String CSV_HEADER = "point,x_in,y_in,heading_deg,hive_frame_distance_in,"
            + "target_alliance,target_side,reads,matching_reads,match_percent,max_match_width_px,learned_ids\n";

    private final EdgeDetector captureButton = new EdgeDetector(this::startCapture);
    private final List<String> rows = new ArrayList<>();
    private Alliance startAlliance = Alliance.RED;
    private StartSide startSide = StartSide.AUDIENCE;
    private Alliance targetAlliance;
    private StartSide targetSide;
    private final TurretAim turretAim = new TurretAim(Alliance.RED);
    private DriveManager drive;
    private DriveControl driveControl;
    private Turret turret;
    private boolean turretLocked;
    private HuskyLens camera;
    private boolean cameraReady;
    private String cameraStatus;
    private HuskyLens.Block[] latest = new HuskyLens.Block[0];
    private long nextReadNs;
    private long nextTelemetryNs;
    private AtomicFile csv;
    private int savedRows;
    private String captureStatus = "Press A to sample a point";
    private String saveStatus = "Waiting for a point";
    private PointCapture capture;

    @Override public void init() {
        camera = hardwareMap.tryGet(HuskyLens.class, "huskylens");
        cameraReady = camera != null && camera.knock();
        if (cameraReady) camera.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        cameraStatus = cameraReady ? "Ready" : "Check I2C connection and the active 'huskylens' configuration";
        drive = new DriveManager(DriveManager.Backend.PEDRO);
        drive.initialize(hardwareMap, false);
        rows.clear();
        savedRows = 0;
        capture = null;
        latest = new HuskyLens.Block[0];
        captureStatus = "Press A to sample a point";
        saveStatus = "Waiting for a point";
        File directory = new File(AppUtil.FIRST_FOLDER, "huskyLensRange");
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(new Date());
        csv = new AtomicFile(new File(directory, "hive_range_" + stamp + ".csv"));
    }

    @Override public void init_loop() {
        if (gamepad1.x) startAlliance = Alliance.RED;
        if (gamepad1.b) startAlliance = Alliance.BLUE;
        if (gamepad1.dpad_down) startSide = StartSide.AUDIENCE;
        if (gamepad1.dpad_up) startSide = StartSide.REAR;
        Pose start = startPose();
        telemetry.addLine("Place robot at the selected TeleOp corner, facing into the field.");
        telemetry.addLine("X: Red | B: Blue | D-pad down: Close | up: Far");
        telemetry.addData("Start", "%s / %s", startAlliance, startSide == StartSide.REAR ? "Far" : "Close");
        telemetry.addData("Placement", "%s corner, back toward the %s wall",
                startAlliance == Alliance.RED ? "Left" : "Right",
                startSide == StartSide.REAR ? "rear" : "audience");
        addPoseTelemetry(start);
        telemetry.addData("HuskyLens", cameraStatus);
        telemetry.update();
    }

    @Override public void start() {
        drive.start();
        drive.follower().setPose(startPose());
        driveControl = new DriveControl(drive.drive(), gamepad1, true, false);
        turret = new Turret(hardwareMap);
        turret.init();
        targetAlliance = startAlliance;
        targetSide = startSide;
        captureButton.wasPressed = gamepad1.a;
        nextReadNs = nextTelemetryNs = System.nanoTime();
    }

    @Override public void loop() {
        driveControl.update();
        drive.update();
        Pose pose = drive.follower().pose();
        if (capture == null) updateTarget();
        trackTarget(pose);
        captureButton.update(gamepad1.a);
        if (capture != null && capture.movedFrom(pose)) {
            capture = null;
            captureStatus = "Robot moved. Hold still and press A again.";
        } else if (capture != null && !turretLocked) {
            capture = null;
            captureStatus = "Turret moved off target. Wait for lock and press A again.";
        }

        long now = System.nanoTime();
        if (capture != null && now - capture.startedNs >= CAPTURE_NS) finishCapture();
        if (cameraReady && now >= nextReadNs) readCamera();
        if (now >= nextTelemetryNs) {
            showTelemetry(pose);
            nextTelemetryNs = now + TELEMETRY_INTERVAL_NS;
        }
    }

    private void readCamera() {
        try {
            latest = camera.blocks();
        } catch (RuntimeException failure) {
            cameraReady = false;
            cameraStatus = "Read failed. Check I2C and re-init.";
            latest = new HuskyLens.Block[0];
            capture = null;
            captureStatus = "Camera read failed. Point discarded.";
            return;
        }
        nextReadNs = System.nanoTime() + READ_INTERVAL_NS;
        if (capture != null) capture.addRead(latest);
    }

    @Override public void stop() {
        try {
            if (drive != null) drive.stop();
        } finally {
            if (turret != null) turret.stop();
            if (savedRows < rows.size()) savePoints();
        }
    }

    private Pose startPose() {
        return FieldPoses.allianceCorner(startAlliance, startSide == StartSide.REAR);
    }

    private void updateTarget() {
        if (gamepad2.x) targetAlliance = Alliance.RED;
        if (gamepad2.b) targetAlliance = Alliance.BLUE;
        if (gamepad2.dpad_down) targetSide = StartSide.AUDIENCE;
        if (gamepad2.dpad_up) targetSide = StartSide.REAR;
    }

    private void trackTarget(Pose pose) {
        turretAim.setAlliance(targetAlliance);
        TurretAim.Cell cell = targetSide == StartSide.REAR ? TurretAim.Cell.FAR : TurretAim.Cell.CLOSE;
        turretAim.updateForFixedCell(pose, cell);
        turret.aimAt(turretAim.getTurretAngle());
        turret.update();
        turretLocked = turret.isTurretNearTarget(TURRET_LOCK_TOLERANCE_DEG);
    }

    private void startCapture() {
        if (!cameraReady || capture != null) return;
        if (!turretLocked) {
            captureStatus = "Wait for the turret to lock, then press A again.";
            return;
        }
        long now = System.nanoTime();
        capture = new PointCapture(drive.follower().pose(), targetAlliance, targetSide, now);
        nextReadNs = now;
    }

    private void finishCapture() {
        PointCapture point = capture;
        capture = null;
        if (point.reads == 0) {
            captureStatus = "No camera reads. Press A to resample.";
            return;
        }
        rows.add(point.csvRow(rows.size() + 1));
        captureStatus = String.format(Locale.US, "Point %d: %d/%d matching reads (%.0f%%)",
                rows.size(), point.matches, point.reads, point.matchPercent());
        savePoints();
    }

    private void savePoints() {
        File folder = csv.getBaseFile().getParentFile();
        FileOutputStream output = null;
        try {
            if (!folder.isDirectory() && !folder.mkdirs() && !folder.isDirectory()) {
                throw new IOException("Could not create " + folder);
            }
            output = csv.startWrite();
            output.write((CSV_HEADER + String.join("", rows)).getBytes(StandardCharsets.UTF_8));
            csv.finishWrite(output);
            savedRows = rows.size();
            saveStatus = savedRows + " points saved to " + csv.getBaseFile().getName();
        } catch (IOException failure) {
            if (output != null) csv.failWrite(output);
            saveStatus = "Save failed: " + failure.getMessage();
        }
    }

    private void addPoseTelemetry(Pose pose) {
        telemetry.addData("Pedro pose (in / deg)", "(%.2f, %.2f) / %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    private void showTelemetry(Pose pose) {
        addPoseTelemetry(pose);
        telemetry.addData("Hive frame center (in)", "%.1f away", pose.distance(FieldLandmarks.HIVE_FRAME_CENTER));
        telemetry.addData("HuskyLens", cameraStatus);
        int first = HuskyLensHiveTags.firstLearnedId(targetAlliance, targetSide);
        telemetry.addData("Target Cell", "%s / %s, learned IDs %d–%d", targetAlliance, targetSide,
                first, first + HuskyLensHiveTags.TAGS_PER_CELL - 1);
        telemetry.addData("Turret", "%s, aim %.1f°", turretLocked ? "Locked" : "Aligning",
                Math.toDegrees(turretAim.getTurretAngle()));
        StringJoiner tagText = new StringJoiner(" | ");
        for (HuskyLens.Block block : latest) {
            if (block != null) tagText.add(block.id + " (" + block.width + "x" + block.height + " px)");
        }
        telemetry.addData("Latest tags", tagText.length() == 0 ? "None" : tagText.toString());
        telemetry.addData("Point", capture == null ? captureStatus
                : String.format(Locale.US, "Hold still: %d/%d matching reads", capture.matches, capture.reads));
        telemetry.addData("CSV", saveStatus);
        telemetry.addLine("G1: sticks drive, LB half speed, A samples for 1 second");
        telemetry.addLine("G2 target: X Red / B Blue, D-pad down Audience / up Rear");
        telemetry.update();
    }

    private static final class PointCapture {
        final Pose pose;
        final Alliance alliance;
        final StartSide side;
        final long startedNs;
        final TreeSet<Integer> observedIds = new TreeSet<>();
        int reads;
        int matches;
        int maxMatchWidth;

        PointCapture(Pose pose, Alliance alliance, StartSide side, long startedNs) {
            this.pose = pose;
            this.alliance = alliance;
            this.side = side;
            this.startedNs = startedNs;
        }

        boolean movedFrom(Pose current) {
            return current.distance(pose) > MAX_SAMPLE_DRIFT_IN
                    || Math.abs(Math.IEEEremainder(current.heading() - pose.heading(), 2 * Math.PI)) > MAX_SAMPLE_TURN_RAD;
        }

        void addRead(HuskyLens.Block[] blocks) {
            int first = HuskyLensHiveTags.firstLearnedId(alliance, side);
            boolean matched = false;
            reads++;
            for (HuskyLens.Block tag : blocks) {
                if (tag == null || tag.id <= 0) continue;
                observedIds.add(tag.id);
                if (tag.id >= first && tag.id < first + HuskyLensHiveTags.TAGS_PER_CELL) {
                    matched = true;
                    maxMatchWidth = Math.max(maxMatchWidth, tag.width);
                }
            }
            if (matched) matches++;
        }

        double matchPercent() { return reads == 0 ? 0 : 100.0 * matches / reads; }

        String csvRow(int number) {
            StringJoiner ids = new StringJoiner(" ");
            for (int id : observedIds) ids.add(Integer.toString(id));
            return String.format(Locale.US, "%d,%.3f,%.3f,%.2f,%.3f,%s,%s,%d,%d,%.1f,%d,%s%n",
                    number, pose.x(), pose.y(), Math.toDegrees(pose.heading()), pose.distance(FieldLandmarks.HIVE_FRAME_CENTER),
                    alliance, side, reads, matches, matchPercent(), maxMatchWidth, ids);
        }
    }
}
