package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.psilynx.psikit.core.Logger;

@Configurable
public class Intake implements Subsystem {

    //---------------- Subsystems ----------------
    public Ramp ramp;
    public Spinner spinner;
    public Transfer transfer;

    public enum Mode { STOPPED, INTAKING, FULL, OUTTAKING, FIRING }

    private static final double HOLD_POWER = 0.3;
    // Spinner + transfer power while firing. At 1.0 four balls go through in ~200 ms and the flywheel dips
    // stack (2026-11-29 logs). Lower it in Panels to space the balls out so the wheel recovers between them.
    public static double firePower = 0.75;
    // Feed pause after ball 1 (off by default, untried): in FIRING, from firePauseStartMs to firePauseStartMs +
    // firePauseMs (ms) after the switch to FIRING, the spinner and transfer stop (power 0) with the blocker still
    // open, then feeding goes on at firePower. Why: the balls touch, so ball 2 reaches the flywheel only
    // ~100-110 ms after ball 1 (at firePower 0.75 or 0.55) while the wheel is still slowed by ball 1, and it
    // flies lowest. Ball 1 reaches the wheel roughly ~90 ms after fire start, so the default pause starts as it
    // leaves and holds ball 2 back while the wheel recovers. Timed from the mode switch because no beam can
    // tell when ball 1 has left (the balls touch).
    public static boolean firePauseEnabled = false;
    public static double firePauseStartMs = 100;
    public static double firePauseMs = 150;
    private long firingStartNs; // System.nanoTime() when the mode last switched to FIRING
    private boolean firePauseActive = false;
    // Diagnostics can command the motors directly until a control or action requests a mode.
    private Mode requestedMode;
    private Mode mode = Mode.STOPPED;

    //---------------- Constructor ----------------
    public Intake(HardwareMap map) {
        ramp = new Ramp(map);
        spinner = new Spinner(map);
        transfer = new Transfer(map);
    }

    //---------------- Methods ----------------
    public void intakeIn(){
        spinner.setSpinnerSpinIn();
        transfer.setTransferIn();
    }

    public void intakeOut(){
        spinner.setSpinnerSpinOut();
        transfer.setTransferOut();
    }

    public void intakeIn(double pow){
        spinner.setSpinnerSpinIn(pow);
        transfer.setTransferIn(pow);
    }

    public void intakeOut(double pow){
        spinner.setSpinnerSpinOut(pow);
        transfer.setTransferOut(pow);
    }

    public void intakeStop(){
        spinner.setSpinnerSpinZero();
        transfer.setTransferZero();
    }

    public void collect() { requestedMode = Mode.INTAKING; }
    public void eject() { requestedMode = Mode.OUTTAKING; }
    public void stopCollecting() { requestedMode = Mode.STOPPED; }
    public Mode getMode() { return mode; }

    /** Resolve collection, driver eject override, and the outtake's feed request in one place. */
    public void updateCommands(boolean firing) {
        firePauseActive = false;
        if (requestedMode == Mode.OUTTAKING) {
            mode = Mode.OUTTAKING;
            intakeOut();
        } else if (firing) {
            // Any switch into FIRING (also after an eject or a stop) starts a new pause timer
            if (mode != Mode.FIRING) firingStartNs = System.nanoTime();
            mode = Mode.FIRING;
            firePauseActive = isInFirePause(System.nanoTime());
            if (firePauseActive) intakeStop(); // the blocker stays open below (mode is FIRING)
            else intakeIn(firePower);
        } else if (requestedMode == Mode.INTAKING) {
            if (spinner.isFull()) {
                mode = Mode.FULL;
                spinner.setSpinnerSpinIn(HOLD_POWER);
                transfer.setTransferIn(0.2);
            } else {
                mode = Mode.INTAKING;
                spinner.setSpinnerSpinIn();
                if (spinner.getBallCount() >= 1) transfer.setTransferIn(0.12);
                else transfer.setTransferIn();
            }
        } else if (requestedMode == Mode.STOPPED || mode == Mode.FIRING) {
            mode = Mode.STOPPED;
            intakeStop();
        } else {
            return;
        }

        boolean open = mode == Mode.FIRING;
        if (open != transfer.isBlockerOpen()) {
            if (open) transfer.openBlocker();
            else transfer.closeBlocker();
        }
    }

    /** Whether the feed pause window (firePauseStartMs .. + firePauseMs after the switch to FIRING) covers now. */
    private boolean isInFirePause(long nowNs) {
        if (!firePauseEnabled) return false;
        double sinceStartMs = (nowNs - firingStartNs) / 1_000_000.0;
        return sinceStartMs >= firePauseStartMs && sinceStartMs < firePauseStartMs + firePauseMs;
    }

    /** Stop the feed motors and close the blocker even if the OpMode never updates again. */
    public void stopFeed() {
        mode = Mode.STOPPED;
        firePauseActive = false;
        try {
            spinner.stop();
        } finally {
            transfer.stop();
        }
    }

    //---------------- Logging ----------------
    /**
     * Feed state every loop. The switch to FIRING is the moment feeding starts (the robot's only feed timing:
     * the balls touch, so no beam separates them), and the powers show what each motor was asked for.
     * StreamMan lines these up with video of the shots.
     */
    @Override
    public void logPsiKitData() {
        Logger.recordOutput("Intake/Mode", mode.name());
        Logger.recordOutput("Intake/SpinnerPower", spinner.getSpinnerPow());
        Logger.recordOutput("Intake/TransferPower", transfer.getTransferPow());
        Logger.recordOutput("Intake/BlockerOpen", transfer.isBlockerOpen());
        Logger.recordOutput("Intake/BallCount", spinner.getBallCount());
        Logger.recordOutput("Intake/FirePower", firePower);
        Logger.recordOutput("Intake/FirePause", firePauseActive); // feed paused after ball 1 (firePauseEnabled)
    }

    //---------------- Interface Methods ----------------
    @Override
    public void init(){
        requestedMode = null;
        mode = Mode.STOPPED;
        firePauseActive = false;
        ramp.init();
        spinner.init();
        transfer.init();
    }

    @Override
    public void update(){
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Intake/Ramp")) {
            ramp.update();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Intake/Spinner")) {
            spinner.update();
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Intake/Transfer")) {
            transfer.update();
        }
    }

    @Override
    public void stop(){
        requestedMode = null;
        try {
            stopFeed();
        } finally {
            ramp.stop();
        }
    }
}
