package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.outtake.Turret;
import org.firstinspires.ftc.teamcode.utility.EdgeDetector;

import java.util.List;

/**
 * Finds which analog port the turret servo's feedback (encoder) wire is plugged into.
 *
 * Reads all four analog ports on every hub straight from the bulk read, so a port works here even if it isn't in
 * the robot config. Move the turret and watch for the port whose voltage swings: that's the encoder. Then put that
 * hub and port in the config as "turret_left_analog" (the name Turret reads, whichever servo the wire comes from).
 *
 * Gamepad 1:
 *   A            start / stop an automatic sweep between sweepMin and sweepMax (Panels)
 *   left stick X move the turret by hand (when not sweeping)
 *   B            go to the start position (0.5, straight back)
 *   Y            reset the min / max seen on every port
 *
 * Nothing moves during Init. At Start the turret goes to 0.5.
 */
@Configurable
@Disabled
@TeleOp(name = "Turret Encoder Finder", group = "Test")
public class TurretEncoderFinder extends OpMode {

    //---------------- Tunable (Panels) ----------------
    public static double sweepMin = 0.35;
    public static double sweepMax = 0.65;
    public static double manualVel = 0.3;     // servo units per second at full stick
    public static double movingThresholdV = 0.3; // a swing bigger than this is flagged as the encoder

    //---------------- Constants ----------------
    private static final int ANALOG_PORTS = 4;

    //---------------- Hardware ----------------
    private List<LynxModule> hubs;
    private Turret turret;

    //---------------- Software ----------------
    private JoinedTelemetry joinedTelemetry;
    private String[] hubNames;
    private double[][] minV, maxV, nowV;
    private boolean sweeping;
    private boolean sweepUp = true;
    private final EdgeDetector aButton = new EdgeDetector(() -> sweeping = !sweeping);
    private final EdgeDetector bButton = new EdgeDetector(this::center);
    private final EdgeDetector yButton = new EdgeDetector(this::resetRanges);

    //---------------- OpMode ----------------
    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        hubNames = new String[hubs.size()];
        for (int h = 0; h < hubs.size(); h++) {
            LynxModule hub = hubs.get(h);
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            String name = hardwareMap.getNamesOf(hub).isEmpty() ? "hub " + h : hardwareMap.getNamesOf(hub).iterator().next();
            hubNames[h] = name + (hub.isParent() ? " (Control Hub)" : "");
        }
        minV = new double[hubs.size()][ANALOG_PORTS];
        maxV = new double[hubs.size()][ANALOG_PORTS];
        nowV = new double[hubs.size()][ANALOG_PORTS];
        resetRanges();

        turret = new Turret(hardwareMap);
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void init_loop() {
        readAnalog();
        joinedTelemetry.addLine("Turret Encoder Finder: press Start. The turret goes to 0.5 (straight back).");
        joinedTelemetry.addLine("Then A sweeps it; watch for the port whose voltage swings.");
        addAnalogTelemetry();
        joinedTelemetry.update();
    }

    @Override
    public void start() {
        turret.init(); // moves to 0.5
        sweeping = false;
        resetRanges();
    }

    @Override
    public void loop() {
        aButton.update(gamepad1.a);
        bButton.update(gamepad1.b);
        yButton.update(gamepad1.y);

        if (sweeping) {
            sweep();
        } else {
            if (Math.abs(gamepad1.left_stick_x) > 0.1) turret.setTurretVel(-gamepad1.left_stick_x * manualVel); // stick right = turn right
            else turret.stopTurret();
        }
        turret.update();
        readAnalog();

        joinedTelemetry.addData("Mode", sweeping ? "SWEEPING (A to stop)" : "MANUAL (left stick X, A to sweep)");
        joinedTelemetry.addData("Turret commanded", "%.3f (target %.3f)", turret.getTurretPos(), turret.getTurretTargetPos());
        addAnalogTelemetry();
        joinedTelemetry.addLine("B: back to 0.5. Y: reset min/max.");
        joinedTelemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
    }

    //---------------- Helpers ----------------
    private void sweep() {
        if (turret.isTurretAtTarget()) sweepUp = !sweepUp;
        double target = sweepUp ? sweepMax : sweepMin;
        if (turret.getTurretTargetPos() != target) turret.moveTurret(target);
    }

    private void center() {
        sweeping = false;
        turret.moveTurret(0.5);
    }

    private void readAnalog() {
        for (int h = 0; h < hubs.size(); h++) {
            LynxModule.BulkData data = hubs.get(h).getBulkData(); // one bulk read per hub, all ports
            for (int p = 0; p < ANALOG_PORTS; p++) {
                double v = data.getAnalogInputVoltage(p);
                nowV[h][p] = v;
                minV[h][p] = Math.min(minV[h][p], v);
                maxV[h][p] = Math.max(maxV[h][p], v);
            }
        }
    }

    private void resetRanges() {
        for (int h = 0; h < minV.length; h++) {
            for (int p = 0; p < ANALOG_PORTS; p++) {
                minV[h][p] = Double.POSITIVE_INFINITY;
                maxV[h][p] = Double.NEGATIVE_INFINITY;
            }
        }
    }

    private void addAnalogTelemetry() {
        for (int h = 0; h < hubs.size(); h++) {
            joinedTelemetry.addLine("--- " + hubNames[h] + " ---");
            for (int p = 0; p < ANALOG_PORTS; p++) {
                double range = maxV[h][p] - minV[h][p];
                boolean moving = Double.isFinite(range) && range > movingThresholdV;
                joinedTelemetry.addData("  analog " + p, "%.3f V  (min %.3f  max %.3f)%s",
                        nowV[h][p], finiteOr0(minV[h][p]), finiteOr0(maxV[h][p]),
                        moving ? "  <-- SWINGS: ENCODER?" : "");
            }
        }
    }

    private static double finiteOr0(double v) {
        return Double.isFinite(v) ? v : 0;
    }
}
