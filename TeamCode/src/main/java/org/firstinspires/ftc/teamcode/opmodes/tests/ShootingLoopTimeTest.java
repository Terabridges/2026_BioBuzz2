package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intake.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Turret;
import org.firstinspires.ftc.teamcode.utility.BulkReadClock;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;
import org.firstinspires.ftc.teamcode.utility.shooterUtility.ShooterData;

import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Measures how loop time affects shooting: the same manual shot as MainTeleOp (hold Y), in a loop with
 * everything else stripped out, padded to a chosen loop time so the settings can be compared.
 *
 * <p>Left out on purpose: drive and the Pinpoint (~5.5 ms I2C read), PsiKit (it bulk-reads every hub), the
 * Expansion Hub bulk read (~3.5 ms; nothing read here is on it: the transfer motor and lights are outputs),
 * the beam sensors (no ball count: Y fires until let go, like the manual shot), turret updates (it turns to
 * straight ahead during the first second after Start, then is never updated again), vision, lights. Each loop
 * bulk-reads only the Control Hub (flywheel
 * encoder). The feed motors and blocker are written only when the feed changes. Telemetry is sent only when
 * not shooting (each send is a slow loop).
 *
 * <p>"FAST" runs as fast as it can. The other settings wait at the start of each loop until that many ms since
 * the last loop started, so the flywheel PID and feed see the same timing a slower OpMode would give them.
 *
 * <p>Per setting it measures dips: a dip starts when RPM falls more than dipStartRPM below target (from speed)
 * and ends when it's back within Outtake.rpmTolerance. Depth = target − lowest RPM; recovery = start to end;
 * overshoot = highest RPM above target in the overshootWindowMs after it ends. Several balls close together
 * can be one long dip. Accuracy: tally made / missed balls by hand with RB / LB.
 *
 * <p>Every loop with the flywheel on is saved to /sdcard/FIRST/shotLoopTest/shotLoopTest_[time].csv at Stop.
 *
 * <p>Gamepad 1:
 * <pre>
 *   A            flywheel on / off
 *   Y (hold)     manual shot: flywheel on, feeds once RPM is in tolerance, until let go
 *   RT / LT      intake in / out, to load balls (blocker stays closed)
 *   D-pad up/dn  faster / slower loop time setting (FAST, 15, 20, 25, 30, 40 ms)
 *   RB / LB      +1 made / +1 missed for the current setting
 *   B            clear the current setting's results
 * </pre>
 * <p>Gamepad 2 (same buttons as MainTeleOp's offsets), on top of the table / override values:
 * <pre>
 *   D-pad up/dn  hood +/- 0.01
 *   RB / LB      RPM +/- 25
 *   B            clear both offsets
 * </pre>
 * Put the robot facing the Cell (the turret points straight ahead) at a tape-measured distance and set
 * distanceIn in Panels to it.
 */
@Configurable
@Disabled
@TeleOp(name = "Shooting Loop Time Test", group = "Test")
public class ShootingLoopTimeTest extends OpMode {

    //---------------- Tunable (Panels) ----------------
    public static double distanceIn = 60;      // turret pivot to the Cell; RPM and hood come from ShooterData
    public static double rpmOverride = 0;      // > 0: use this RPM instead of the table
    public static double hoodOverride = 0;     // > 0: use this hood position instead of the table
    public static double loadTransferPower = 0.45; // transfer while loading with RT, same as Test Shot
    public static double dipStartRPM = 100;    // a drop bigger than this below target counts as a dip
    public static double overshootWindowMs = 300;
    public static double rpmStep = 25;         // gamepad 2 RB / LB
    public static double hoodStep = 0.01;      // gamepad 2 D-pad up / down

    //---------------- Constants ----------------
    private static final double[] LOOP_SETTINGS_MS = {0, 15, 20, 25, 30, 40}; // 0 = as fast as possible
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double TELEMETRY_PERIOD_MS = 500;
    private static final int MAX_CSV_ROWS = 200_000; // ~15 min at 200 Hz
    // Turret 180 deg at 480 deg/s is ~0.4 s, plus a few loops for its exact write once it stops
    private static final double TURRET_SETTLE_MS = 1000;

    //---------------- Hardware ----------------
    private List<LynxModule> readHubs;
    private Shooter shooter;
    private Transfer transfer;
    private DcMotorEx spinner;
    private Turret turret;

    //---------------- Software ----------------
    private final ShooterData shooterData = new ShooterData();
    private int setting = 0;
    private final Stats[] stats = new Stats[LOOP_SETTINGS_MS.length];

    private boolean flywheelOn = false;
    private boolean firing = false;
    private boolean turretSettling = false; // turning to straight ahead after Start; no shots until done
    private Feed feed = null; // null = not written yet
    private double appliedHood = Double.NaN;   // what the Shooter actually got (clamped)
    private double requestedHood = Double.NaN; // table/override + offset
    private double targetRPM = 0;
    private double rpmOffset = 0;  // gamepad 2
    private double hoodOffset = 0; // gamepad 2

    private long lastLoopStartNs = 0;
    private long startNs = 0;
    private long lastTelemetryNs = 0;
    private double windowLoopMsSum = 0, windowLoopMsMax = 0;
    private int windowLoops = 0;

    // Dip tracking
    private boolean settled = false;      // reached target since the flywheel came on, so a drop is a dip
    private boolean inDip = false;
    private long dipStartNs = 0;
    private double dipMinRPM = 0;
    private boolean inOvershootWindow = false;
    private long recoveredNs = 0;
    private double overshootMax = 0;

    private final List<String> csvRows = new ArrayList<>();
    private String fileStatus = "not saved yet (saves at Stop)";

    private enum Feed { STOP, LOAD, EJECT, FIRE }

    //---------------- Buttons ----------------
    private final EdgeDetector flywheelButton = new EdgeDetector(() -> flywheelOn = !flywheelOn);
    private final EdgeDetector slowerButton = new EdgeDetector(() -> changeSetting(1));
    private final EdgeDetector fasterButton = new EdgeDetector(() -> changeSetting(-1));
    private final EdgeDetector madeButton = new EdgeDetector(() -> stats[setting].made++);
    private final EdgeDetector missedButton = new EdgeDetector(() -> stats[setting].missed++);
    private final EdgeDetector clearButton = new EdgeDetector(() -> stats[setting] = new Stats());
    private final EdgeDetector rpmUpButton = new EdgeDetector(() -> rpmOffset += rpmStep);
    private final EdgeDetector rpmDownButton = new EdgeDetector(() -> rpmOffset -= rpmStep);
    private final EdgeDetector hoodUpButton = new EdgeDetector(() -> hoodOffset += hoodStep);
    private final EdgeDetector hoodDownButton = new EdgeDetector(() -> hoodOffset -= hoodStep);
    private final EdgeDetector clearOffsetsButton = new EdgeDetector(() -> { rpmOffset = 0; hoodOffset = 0; });

    //---------------- OpMode ----------------
    @Override
    public void init() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        readHubs = new ArrayList<>();
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            if (hub.isParent()) readHubs.add(hub); // the flywheel encoder is on the Control Hub
        }
        if (readHubs.isEmpty()) readHubs.addAll(hubs);

        shooter = new Shooter(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap);
        // The spinner motor without the Spinner class, which reads the beam sensors (Expansion Hub) every loop
        spinner = hardwareMap.get(DcMotorEx.class, "spinner");
        spinner.setDirection(DcMotorSimple.Direction.REVERSE);
        spinner.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        spinner.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        for (int i = 0; i < stats.length; i++) stats[i] = new Stats();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Shooting Loop Time Test. Nothing moves until Start; then the turret turns straight ahead.");
        telemetry.addLine("Point the robot at the Cell.");
        telemetry.addData("Distance (Panels distanceIn)", "%.1f in", distanceIn);
        telemetry.addLine("A flywheel, hold Y shoot, RT/LT load, D-pad loop time, RB made, LB missed, B clear");
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.init();
        transfer.init();
        turret.init();   // 0.5 = straight back...
        turret.aimAt(0); // ...then swing to straight ahead (rate-limited, ~0.4 s). See updateTurretUntilSettled
        turretSettling = true;
        spinner.setPower(0);
        feed = Feed.STOP;
        startNs = System.nanoTime();
        lastTelemetryNs = startNs;
    }

    @Override
    public void loop() {
        waitForLoopSetting();
        long now = System.nanoTime();
        double loopMs = lastLoopStartNs == 0 ? 0 : (now - lastLoopStartNs) / 1e6;
        lastLoopStartNs = now;
        BulkReadClock.update(readHubs);

        updateButtons();
        updateTargets();
        updateTurretUntilSettled(now);
        updateFiring();
        applyFeed(chooseFeed());
        shooter.update();

        boolean shooting = shooter.getTargetRPM() > 0;
        if (shooting && loopMs > 0) {
            stats[setting].addLoop(loopMs);
            windowLoopMsSum += loopMs;
            windowLoopMsMax = Math.max(windowLoopMsMax, loopMs);
            windowLoops++;
        }
        updateDips(now);
        if (shooting) recordRow(now, loopMs);

        // Only send telemetry when it can't slow a shot or a recovery
        boolean quiet = !firing && !inDip && !inOvershootWindow;
        if (quiet && (now - lastTelemetryNs) / 1e6 >= TELEMETRY_PERIOD_MS) {
            addTelemetry();
            lastTelemetryNs = now;
            windowLoopMsSum = 0;
            windowLoopMsMax = 0;
            windowLoops = 0;
        }
    }

    @Override
    public void stop() {
        try {
            saveCsv();
        } finally {
            try {
                shooter.stop();
            } finally {
                try {
                    transfer.stop();
                } finally {
                    spinner.setPower(0);
                }
            }
        }
    }

    //---------------- Loop timing ----------------
    /** Waits until the chosen loop time has passed since the last loop started (nothing for FAST). */
    private void waitForLoopSetting() {
        double settingMs = LOOP_SETTINGS_MS[setting];
        if (settingMs <= 0 || lastLoopStartNs == 0) return;
        long deadline = lastLoopStartNs + (long) (settingMs * 1e6);
        long remaining;
        while ((remaining = deadline - System.nanoTime()) > 0) {
            if (remaining > 2_000_000L) {
                try {
                    Thread.sleep(1);
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    return;
                }
            }
            // The last 2 ms spin, for an accurate period
        }
    }

    private void changeSetting(int step) {
        setting = Math.max(0, Math.min(LOOP_SETTINGS_MS.length - 1, setting + step));
        // Don't let a dip in progress count toward the new setting
        inDip = false;
        inOvershootWindow = false;
    }

    //---------------- Shooting ----------------
    private void updateButtons() {
        flywheelButton.update(gamepad1.a);
        slowerButton.update(gamepad1.dpad_down);
        fasterButton.update(gamepad1.dpad_up);
        madeButton.update(gamepad1.right_bumper);
        missedButton.update(gamepad1.left_bumper);
        clearButton.update(gamepad1.b);
        if (gamepad1.y) flywheelOn = true;

        rpmUpButton.update(gamepad2.right_bumper);
        rpmDownButton.update(gamepad2.left_bumper);
        hoodUpButton.update(gamepad2.dpad_up);
        hoodDownButton.update(gamepad2.dpad_down);
        clearOffsetsButton.update(gamepad2.b);
    }

    private void updateTargets() {
        double tableRPM = shooterData.getRPMVal(distanceIn);
        double tableHood = shooterData.getAngleVal(distanceIn);
        double baseRPM = rpmOverride > 0 ? rpmOverride : (tableRPM == shooterData.INVALID ? 0 : tableRPM);
        double baseHood = hoodOverride > 0 ? hoodOverride : tableHood;
        targetRPM = baseRPM > 0 ? Math.max(0, baseRPM + rpmOffset) : 0; // no table value: stay off
        double hood = baseHood == shooterData.INVALID ? shooterData.INVALID : baseHood + hoodOffset;

        shooter.setTargetRPM(flywheelOn ? targetRPM : 0);
        // Compare with the last request, not the clamped result, or an offset past the hood's limit would
        // rewrite the servo every loop
        if (hood != shooterData.INVALID && (Double.isNaN(requestedHood) || Math.abs(hood - requestedHood) > 0.002)) {
            requestedHood = hood;
            shooter.setHoodPos(hood);
            appliedHood = shooter.getHoodPos(); // Shooter clamps it to its limits
        }
    }

    /**
     * The turret only moves once, at Start. Turret writes the servos only in update(), so update it until it has
     * reached straight ahead and had time for its final exact write, then never again: update() also reads the
     * turret encoder, which is on the Expansion Hub.
     */
    private void updateTurretUntilSettled(long now) {
        if (!turretSettling) return;
        turret.update();
        if (turret.isTurretAtTarget() && (now - startNs) / 1e6 >= TURRET_SETTLE_MS) turretSettling = false;
    }

    /** Same as MainTeleOp's manual shot: start once RPM is in tolerance, then feed until Y is let go. */
    private void updateFiring() {
        if (!gamepad1.y || !flywheelOn || shooter.getTargetRPM() <= 0 || turretSettling) {
            firing = false;
        } else if (!firing && shooter.isAtRPM(Outtake.rpmTolerance)) {
            firing = true;
        }
    }

    private Feed chooseFeed() {
        if (firing) return Feed.FIRE;
        boolean in = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean out = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        if (in && !out) return Feed.LOAD;
        if (out && !in) return Feed.EJECT;
        return Feed.STOP;
    }

    /** Writes the feed motors and blocker only when the feed changes. */
    private void applyFeed(Feed next) {
        if (next == feed) return;
        feed = next;
        double spinnerPower;
        switch (next) {
            case FIRE:
                transfer.openBlocker();
                transfer.setTransferIn(Intake.transferFirePower);
                spinnerPower = Intake.intakeFirePower;
                break;
            case LOAD:
                transfer.closeBlocker();
                transfer.setTransferIn(loadTransferPower);
                spinnerPower = 0.98;
                break;
            case EJECT:
                transfer.closeBlocker();
                transfer.setTransferOut(1.0);
                spinnerPower = -0.98;
                break;
            default:
                transfer.closeBlocker();
                transfer.setTransferZero();
                spinnerPower = 0;
                break;
        }
        transfer.update();
        spinner.setPower(spinnerPower);
    }

    //---------------- Measuring ----------------
    private void updateDips(long now) {
        double target = shooter.getTargetRPM();
        if (target <= 0) {
            settled = false;
            inDip = false;
            inOvershootWindow = false;
            return;
        }
        double rpm = shooter.getCurrentRPM();
        double below = target - rpm;
        Stats s = stats[setting];

        if (inDip) {
            dipMinRPM = Math.min(dipMinRPM, rpm);
            if (below <= Outtake.rpmTolerance) {
                inDip = false;
                s.addDip(target - dipMinRPM, (now - dipStartNs) / 1e6);
                inOvershootWindow = true;
                recoveredNs = now;
                overshootMax = rpm - target;
            }
            return;
        }

        if (inOvershootWindow) {
            overshootMax = Math.max(overshootMax, rpm - target);
            if ((now - recoveredNs) / 1e6 >= overshootWindowMs || below > dipStartRPM) {
                s.addOvershoot(Math.max(0, overshootMax));
                inOvershootWindow = false;
            }
        }

        if (!settled) {
            settled = Math.abs(below) <= Outtake.rpmTolerance; // spin-up from 0 isn't a dip
        } else if (below > dipStartRPM) {
            inDip = true;
            dipStartNs = now;
            dipMinRPM = rpm;
        }
    }

    private void recordRow(long now, double loopMs) {
        if (csvRows.size() >= MAX_CSV_ROWS) return;
        Stats s = stats[setting];
        csvRows.add(String.format(Locale.US, "%.4f,%.0f,%.2f,%.0f,%.1f,%.4f,%.3f,%d,%d,%d,%d",
                (now - startNs) / 1e9, LOOP_SETTINGS_MS[setting], loopMs, shooter.getTargetRPM(),
                shooter.getCurrentRPM(), shooter.getCurrentPower(), appliedHood, firing ? 1 : 0, inDip ? 1 : 0,
                s.made, s.missed));
    }

    private void saveCsv() {
        if (csvRows.isEmpty()) return;
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        File folder = new File(AppUtil.FIRST_FOLDER, "shotLoopTest");
        File file = new File(folder, "shotLoopTest_" + stamp + ".csv");
        try {
            if (!folder.exists() && !folder.mkdirs()) throw new java.io.IOException("can't create " + folder);
            try (FileWriter writer = new FileWriter(file, false)) {
                writer.write("time_s,loop_setting_ms,loop_ms,target_rpm,rpm,power,hood,firing,in_dip,made,missed\n");
                for (String row : csvRows) writer.write(row + "\n");
            }
            fileStatus = csvRows.size() + " rows in " + file.getName();
        } catch (Exception e) {
            fileStatus = "save failed: " + e.getMessage();
        }
    }

    private void addTelemetry() {
        if (turretSettling) telemetry.addLine("Turret turning to straight ahead; shots wait for it");
        String state = !flywheelOn ? "off"
                : firing ? "FIRING"
                : shooter.isAtRPM(Outtake.rpmTolerance) ? "READY (hold Y)" : "spinning up";
        telemetry.addData("Loop setting (D-pad)", "%s  (actual avg %.1f, max %.1f ms)",
                settingLabel(setting), windowLoops > 0 ? windowLoopMsSum / windowLoops : 0, windowLoopMsMax);
        telemetry.addData("Flywheel", "%s  %.0f / %.0f RPM", state, shooter.getCurrentRPM(), shooter.getTargetRPM());
        telemetry.addData("Distance (Panels distanceIn)", "%.1f in", distanceIn);
        telemetry.addData("Target RPM / hood", "%.0f / %.3f%s", targetRPM, appliedHood,
                appliedHood != requestedHood ? " (at hood limit)" : "");
        telemetry.addData("GP2 offsets (RB/LB, D-pad, B clear)", "RPM %+.0f, hood %+.3f", rpmOffset, hoodOffset);
        telemetry.addLine("--- per setting: loop | dips: depth avg/max, recovery avg/max | overshoot | made ---");
        for (int i = 0; i < stats.length; i++) {
            Stats s = stats[i];
            if (s.loops == 0 && s.made + s.missed == 0) continue;
            telemetry.addLine(String.format(Locale.US,
                    "%s%s: %.1f ms | %d dips: %.0f/%.0f RPM, %.0f/%.0f ms | +%.0f RPM | %d/%d",
                    i == setting ? "> " : "  ", settingLabel(i), s.avgLoopMs(), s.dips,
                    s.avg(s.depthSum, s.dips), s.depthMax, s.avg(s.recoverySum, s.dips), s.recoveryMax,
                    s.avg(s.overshootSum, s.overshoots), s.made, s.made + s.missed));
        }
        telemetry.addData("CSV", fileStatus);
        telemetry.update();
    }

    private static String settingLabel(int i) {
        return LOOP_SETTINGS_MS[i] <= 0 ? "FAST" : String.format(Locale.US, "%.0f ms", LOOP_SETTINGS_MS[i]);
    }

    /** Results for one loop time setting. */
    private static final class Stats {
        long loops;
        double loopMsSum;
        int dips;
        double depthSum, depthMax;
        double recoverySum, recoveryMax;
        int overshoots;
        double overshootSum;
        int made, missed;

        void addLoop(double ms) {
            loops++;
            loopMsSum += ms;
        }

        void addDip(double depthRPM, double recoveryMs) {
            dips++;
            depthSum += depthRPM;
            depthMax = Math.max(depthMax, depthRPM);
            recoverySum += recoveryMs;
            recoveryMax = Math.max(recoveryMax, recoveryMs);
        }

        void addOvershoot(double rpm) {
            overshoots++;
            overshootSum += rpm;
        }

        double avgLoopMs() { return loops == 0 ? 0 : loopMsSum / loops; }
        double avg(double sum, int n) { return n == 0 ? 0 : sum / n; }
    }
}
