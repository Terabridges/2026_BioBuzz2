package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldLandmarks;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotGeometry;
import org.firstinspires.ftc.teamcode.control.Control;
import org.firstinspires.ftc.teamcode.control.drive.DriveControl;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveManager;
import org.firstinspires.ftc.teamcode.control.intake.IntakeControl;
import org.firstinspires.ftc.teamcode.control.outtake.OuttakeControl;
import org.firstinspires.ftc.teamcode.control.vision.VisionControl;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Shooter;
import org.firstinspires.ftc.teamcode.utility.BulkReadClock;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.ftc.autolog.PsiKitAutoLog;

import java.util.ArrayList;
import java.util.List;

/**
 * The match TeleOp. The buttons live in the Control classes (see doc/gamepadControls.md):
 * <pre>
 * Gamepad 1
 *   sticks    drive (field-centric, flipped 180 on blue)   DriveControl
 *   LB        slow mode while held                   DriveControl
 *   RT / LT   intake in / out                        IntakeControl
 *   A         toggle ramp                            IntakeControl
 *   B         toggle flywheel                        OuttakeControl
 *   X         toggle auto shoot                      OuttakeControl
 *   Y         manual shot: fires while held          OuttakeControl
 *   D-pad down  switch target Cell (close / far)     OuttakeControl
 * Gamepad 2
 *   Start     switch alliance (red / blue), in INIT or during the match   here
 *   X / A     in INIT: select a close / far start corner, overriding an inherited pose   here
 *             during the match: reset the pose to the close / far corner, clear the shot offsets
 *   Y         switch target Cell (close / far), same as gamepad 1 D-pad down   OuttakeControl
 *   Back      recalibrate the Pinpoint gyro (drive held still 0.5 s)          here
 *   D-pad, bumpers, B    shot offsets                OuttakeControl
 * </pre>
 */
@Configurable
@PsiKitAutoLog(rlogPort = 5802)
@TeleOp(name = "MainTeleOp", group = "Main")
public class MainTeleOp extends OpMode {

    private static final DriveManager.Backend DRIVE_BACKEND = DriveManager.Backend.PEDRO;
    private static final boolean USE_RATES = false;
    private static final boolean START_FIELD_CENTRIC = true;

    //---------------- Tunable (Panels) ----------------
    // Fresh follower starts in the audience-left corner with the wall offset on both axes. These are red close;
    // the other three corners are mirrors of it (see startPose, 2026-12-02)
    public static double startX = FieldPoses.AUDIENCE_LEFT_CORNER_START.x() + RobotGeometry.wall;
    public static double startY = FieldPoses.AUDIENCE_LEFT_CORNER_START.y() + RobotGeometry.wall;
    public static double startHeadingDeg = Math.toDegrees(FieldPoses.AUDIENCE_LEFT_CORNER_START.heading());
    public static double imuCalibrateSec = 0.5;
    // How often the telemetry text (Driver Station + Panels) is rebuilt and sent. Each refresh costs ~8-10 ms
    // in that loop (2026-12-05 rlogs), so not more often than drivers can read it. Panels graphs still update.
    public static double telemetryTextPeriodMs = 500;

    private Robot robot;
    private DriveManager drive;
    private DriveControl driveControl;
    private Control[] mechanismControls;
    private String[] controlTimeKeys; // Built once so the loop doesn't make new strings
    private OuttakeControl outtakeControl;
    private IntakeControl intakeControl;

    private JoinedTelemetry joinedTelemetry;
    private TelemetryManager panelsTelemetry;
    private final List<String> panelsText = new ArrayList<>();
    private Long previousPanelsIntervalMs;
    private long lastTelemetry;
    private long lastLoopStartNs;

    List<LynxModule> allHubs;

    private static Alliance alliance = Alliance.RED;
    private static boolean startFar = false; // Start corner picked in INIT; remembered like the alliance
    private boolean startCornerOverridden;
    private long imuCalibratingUntil;

    private final EdgeDetector switchAlliance = new EdgeDetector(this::switchAlliance);
    private final EdgeDetector resetClose = new EdgeDetector(() -> resetToCorner(false));
    private final EdgeDetector resetFar = new EdgeDetector(() -> resetToCorner(true));
    private final EdgeDetector recalibrateImu = new EdgeDetector(this::recalibrateImu);
    // INIT only, separate from the reset detectors so a button held through Start doesn't also reset the pose
    private final EdgeDetector pickClose = new EdgeDetector(() -> pickStartCorner(false));
    private final EdgeDetector pickFar = new EdgeDetector(() -> pickStartCorner(true));

    @Override public void init() {
        bulkCachingInitialization();
        drive = new DriveManager(DRIVE_BACKEND);
        drive.initialize(hardwareMap, true);
        alliance = drive.allianceFromAuto().orElse(alliance);
        startCornerOverridden = false;
        switchAlliance.wasPressed = gamepad2.start;
        pickClose.wasPressed = gamepad2.x;
        pickFar.wasPressed = gamepad2.a;

        robot = new Robot(hardwareMap, telemetry);
        // TeleOp doesn't use the HuskyLens yet, and reading it costs ~10 ms per loop
        robot.vision.setHuskyLensEnabled(false);
        // The pose and velocity are only asked for after Start, once the drive is running
        robot.outtake.setMotionSource(() -> drive.follower().pose(), () -> drive.follower().velocity());
        outtakeControl = new OuttakeControl(robot.outtake, robot.intake.spinner, gamepad1, gamepad2);
        outtakeControl.setAlliance(alliance);
        intakeControl = new IntakeControl(robot.intake, gamepad1);
        mechanismControls = new Control[]{
                new VisionControl(robot.vision, gamepad1, gamepad2),
                outtakeControl,
                intakeControl};
        controlTimeKeys = new String[mechanismControls.length];
        for (int k = 0; k < mechanismControls.length; k++) {
            controlTimeKeys[k] = "LoopTimes (ms)/Control/" + mechanismControls[k].getClass().getSimpleName();
        }

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        joinedTelemetry = new JoinedTelemetry(panelsTelemetry.getWrapper(), telemetry);
        addInitTelemetry();
    }

    @Override public void init_loop() {
        updateBulkReads();
        switchAlliance.update(gamepad2.start);
        pickClose.update(gamepad2.x);
        pickFar.update(gamepad2.a);
        addInitTelemetry();
    }

    private void addInitTelemetry() {
        telemetry.addData("Alliance", "%s (gamepad 2 Start to switch)", alliance);
        drive.addTelemetry(telemetry);
        telemetry.addData("Rates", USE_RATES);
        telemetry.addData("Field Centric", START_FIELD_CENTRIC);
        if (useAutoStartPose()) {
            telemetry.addData("Start pose", "From autonomous (gamepad 2 X = close, A = far to override)");
        } else {
            Pose start = startPose();
            telemetry.addData("Start corner", "%s %s (gamepad 2 X = close, A = far)", alliance, startFar ? "FAR" : "CLOSE");
            telemetry.addData("Start pose", "(%.2f, %.2f) %.0f deg",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addLine("Place the robot in the " + (startFar ? "rear" : "audience") + "-"
                    + (alliance == Alliance.BLUE ? "right" : "left") + " corner, back against the "
                    + (startFar ? "rear" : "audience") + " wall");
        }
        telemetry.update();
    }

    @Override public void start() {
        robot.toInit();
        drive.start();

        if (!useAutoStartPose()) drive.follower().setPose(startPose());
        switchAlliance.wasPressed = gamepad2.start;
        resetClose.wasPressed = gamepad2.x;
        resetFar.wasPressed = gamepad2.a;
        recalibrateImu.wasPressed = gamepad2.back;
        driveControl = new DriveControl(drive.drive(), gamepad1, USE_RATES, START_FIELD_CENTRIC);
        driveControl.setFieldCentricFlipped(alliance == Alliance.BLUE);
        previousPanelsIntervalMs = panelsTelemetry.getUpdateInterval();
        panelsTelemetry.setUpdateInterval(50);
        panelsText.clear();
        lastTelemetry = System.nanoTime();
        lastLoopStartNs = 0;
    }

    @Override public void loop() {
        long now = System.nanoTime();
        long previousLoopStartNs = lastLoopStartNs;
        lastLoopStartNs = now;
        updateBulkReads();

        switchAlliance.update(gamepad2.start);
        resetClose.update(gamepad2.x);
        resetFar.update(gamepad2.a);
        recalibrateImu.update(gamepad2.back);

        // Each block logs its time to PsiKit under "LoopTimes (ms)/..." (no-op without PsiKit)
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/DriveControl")) {
            if (isCalibratingImu(now)) drive.drive().robotCentric(0, 0, 0);
            else driveControl.update();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/DriveUpdate")) {
            drive.update();
        }

        for (int k = 0; k < mechanismControls.length; k++) {
            try (Logger.TimedBlock t = Logger.timeMs(controlTimeKeys[k])) {
                mechanismControls[k].update();
            }
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/RobotUpdate")) {
            robot.update();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/OuttakeLog")) {
            robot.outtake.logPsiKitData(); // Turret commanded vs encoder, firing flags
            logMotion();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Telemetry")) {
            updateTelemetry(now, previousLoopStartNs);
        }
    }

    private void updateTelemetry(long now, long previousLoopStartNs) {
        if (!panelsTelemetry.getShouldUpdateLines()) return;

        Shooter shooter = robot.outtake.shooter;
        boolean refreshText = now - lastTelemetry >= (long) (telemetryTextPeriodMs * 1_000_000.0);
        if (refreshText) {
            if (previousLoopStartNs != 0) {
                joinedTelemetry.addData("Loop time (ms)", "%.2f", (now - previousLoopStartNs) / 1_000_000.0);
            }
            outtakeControl.addTelemetry(joinedTelemetry);
            Logger.recordOutput("Target RPM", shooter.getTargetRPM());
            Logger.recordOutput("Current RPM", shooter.getCurrentRPM());
            Pose pose = drive.follower().pose();
            joinedTelemetry.addData("Alliance", alliance);
            if (isCalibratingImu(now)) joinedTelemetry.addLine("CALIBRATING IMU: hold still");
            joinedTelemetry.addData("Pose", "(%.1f, %.1f) %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            addVelocityTelemetry(pose);

            intakeControl.addTelemetry(joinedTelemetry);
            panelsText.clear();
            panelsText.addAll(panelsTelemetry.getLines());
            lastTelemetry = now;
        } else {
            // Each graph update is a telemetry packet. Keep the latest text in it.
            panelsTelemetry.getLines().addAll(panelsText);
        }
        panelsTelemetry.addData("Target RPM", shooter.getTargetRPM());
        panelsTelemetry.addData("Measured RPM", shooter.getCurrentRPM());
        panelsTelemetry.addData("Raw RPM", shooter.getCurrentRPM());
        panelsTelemetry.addData("Flywheel Power", shooter.getCurrentPower());
        if (refreshText) joinedTelemetry.update();
        else panelsTelemetry.update();
    }

    @Override public void stop() {
        try {
            if (robot != null) robot.stop();
        } finally {
            if (previousPanelsIntervalMs != null) {
                panelsTelemetry.setUpdateInterval(previousPanelsIntervalMs);
                previousPanelsIntervalMs = null;
            }
            if (drive != null) drive.stop();
        }
    }

    /** Robot pose and velocity in the rlog (team frame: inches, in/s, degrees), e.g. to check turret error vs speed. */
    private void logMotion() {
        Pose pose = drive.follower().pose();
        Logger.recordOutput("Robot/X", pose.x());
        Logger.recordOutput("Robot/Y", pose.y());
        Logger.recordOutput("Robot/HeadingDeg", Math.toDegrees(pose.heading()));
        Velocity velocity = drive.follower().velocity();
        if (velocity == null) return;
        Logger.recordOutput("Robot/Vx", velocity.vx);
        Logger.recordOutput("Robot/Vy", velocity.vy);
        Logger.recordOutput("Robot/Speed", Math.hypot(velocity.vx, velocity.vy));
        Logger.recordOutput("Robot/TurnRateDeg", Math.toDegrees(velocity.omega));
    }

    private void addVelocityTelemetry(Pose pose) {
        Velocity velocity = drive.follower().velocity();
        double speed = Math.hypot(velocity.vx, velocity.vy);
        joinedTelemetry.addData("Velocity x / y", "%+.1f / %+.1f in/s", velocity.vx, velocity.vy);
        joinedTelemetry.addData("Speed", "%.2f in/s", speed);
        if (speed > 5) {
            joinedTelemetry.addData("Travel dir / heading", "%.0f / %.0f deg",
                    Math.toDegrees(Math.atan2(velocity.vy, velocity.vx)), Math.toDegrees(pose.heading()));
        } else {
            joinedTelemetry.addData("Travel dir / heading", "(too slow) / %.0f deg", Math.toDegrees(pose.heading()));
        }
    }

    private void switchAlliance() {
        alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        outtakeControl.setAlliance(alliance);
        if (driveControl != null) driveControl.setFieldCentricFlipped(alliance == Alliance.BLUE); // null before Start
    }

    private void pickStartCorner(boolean far) {
        startFar = far;
        startCornerOverridden = true;
    }

    private boolean useAutoStartPose() {
        return drive.resumedFromAuto() && !startCornerOverridden;
    }

    private void resetToCorner(boolean far) {
        drive.follower().setPose(FieldPoses.allianceCorner(alliance, far));
        outtakeControl.clearOffsets();
    }

    private void recalibrateImu() {
        drive.recalibrateImu();
        imuCalibratingUntil = System.nanoTime() + (long) (imuCalibrateSec * 1e9);
    }

    private boolean isCalibratingImu(long now) {
        return now - imuCalibratingUntil < 0;
    }

    /**
     * Pose for the selected alliance and corner when starting fresh or overriding the autonomous pose.
     * Red close is startX/startY/startHeadingDeg. Blue mirrors it across the field's X centerline (right wall),
     * far mirrors it across the Y centerline (rear wall), so all four match FieldPoses.allianceCorner with the
     * default values. Before 2026-12-02 every alliance and corner got red close, so the turret aimed from the
     * wrong spot and field-centric was off by 180 deg in a far corner.
     */
    private Pose startPose() {
        double x = startX, y = startY, headingDeg = startHeadingDeg;
        if (alliance == Alliance.BLUE) {
            x = FieldLandmarks.FIELD_SIZE_INCHES - x;
            headingDeg = 180 - headingDeg;
        }
        if (startFar) {
            y = FieldLandmarks.FIELD_SIZE_INCHES - y;
            headingDeg = -headingDeg;
        }
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private void bulkCachingInitialization() {
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    private void updateBulkReads() {
        // PsiKit already cleared the cache and read the hubs before loop(), so this just records when.
        // Without PsiKit it does the clear + read itself.
        BulkReadClock.update(allHubs);
    }
}
