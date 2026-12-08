package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.psilynx.psikit.core.Logger;

import java.util.Arrays;
import java.util.List;

/** Mechanism hardware and lifecycle. The OpMode owns its drivetrain separately. */
public class Robot {

    //---------------- Subsystems ----------------
    public Intake intake;
    public Outtake outtake;
    public Vision vision;
    private final List<Subsystem> subsystems;
    private final String[] updateTimeKeys; // Built once so the loop doesn't make new strings
    public Command activeAutoCommand = null;

    //---------------- Constructors ----------------
    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        intake = new Intake(hardwareMap);
        outtake = new Outtake(hardwareMap);
        vision = Vision.getInstance(hardwareMap);
        subsystems = Arrays.asList(intake, outtake, vision);
        updateTimeKeys = new String[subsystems.size()];
        for (int k = 0; k < subsystems.size(); k++) {
            updateTimeKeys[k] = "LoopTimes (ms)/Robot/" + subsystems.get(k).getClass().getSimpleName();
        }
    }

    //---------------- Interface Methods ----------------
    public void toInit() {
        for (Subsystem s : subsystems) {
            s.init();
        }
    }

    public void update() {
        // Times go to PsiKit under "LoopTimes (ms)/Robot/..." (no-op without PsiKit)
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Robot/UpdateShooting")) {
            outtake.updateShooting(intake.spinner.getBallCount());
        }
        try (Logger.TimedBlock t = Logger.timeMs("LoopTimes (ms)/Robot/IntakeCommands")) {
            intake.updateCommands(outtake.isFiring());
        }
        for (int k = 0; k < subsystems.size(); k++) {
            try (Logger.TimedBlock t = Logger.timeMs(updateTimeKeys[k])) {
                subsystems.get(k).update();
            }
        }
    }

    public void stop() {
        RuntimeException failure = null;
        for (Subsystem s : subsystems) {
            try {
                s.stop();
            } catch (RuntimeException stopFailure) {
                if (failure == null) failure = stopFailure;
                else if (failure != stopFailure) failure.addSuppressed(stopFailure);
            }
        }
        if (failure != null) throw failure;
    }

    public void logPsiKitData() {
        for (Subsystem s : subsystems) {
            s.logPsiKitData();
        }
    }

}
