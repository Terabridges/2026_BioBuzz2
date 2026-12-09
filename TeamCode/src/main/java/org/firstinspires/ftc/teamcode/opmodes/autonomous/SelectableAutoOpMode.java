package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import org.firstinspires.ftc.teamcode.autonomous.framework.AutoCatalog;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoConfig;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoContext;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoMenu;
import org.firstinspires.ftc.teamcode.autonomous.framework.AutoRoutine;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import java.util.List;

/**
 * Shared nested menu for Auto Select and Auto Path Test. Both use AutoCatalog entries.
 * Selection changes only during init_loop and is frozen when Start is pressed.
 * Keep menu behavior here; route execution belongs in the selected routine.
 */
public abstract class SelectableAutoOpMode extends BaseAutoOpMode {
    private final AutoMenu menu = new AutoMenu(AutoCatalog.ENTRIES);
    private boolean previousUp;
    private boolean previousDown;
    private boolean previousLeft;
    private boolean previousRight;
    private boolean previousA;
    private boolean previousB;
    private boolean previousX;
    private boolean previousY;

    @Override protected final void resetSelection() {
        menu.reset();
        previousUp = false;
        previousDown = false;
        previousLeft = false;
        previousRight = false;
        previousA = false;
        previousB = false;
        previousX = false;
        previousY = false;
    }

    @Override protected final boolean usesRobot() {
        return selectedEntry().requiresRobot;
    }

    @Override protected final boolean usesParkDeadline() {
        return executionMode() == AutoContext.Mode.COMPETITION;
    }

    @Override protected final void updateSelection() {
        if (gamepad1.y && !previousY) menu.toggleHiveDetection();
        if (gamepad1.b && !previousB) menu.back();
        else if (gamepad1.a && !previousA) menu.enter();
        else if (gamepad1.dpad_down && !previousDown) menu.move(1);
        else if (gamepad1.dpad_up && !previousUp) menu.move(-1);
        else if (gamepad1.dpad_left && !previousLeft) menu.adjustWait(-1);
        else if (gamepad1.dpad_right && !previousRight) menu.adjustWait(1);
        else if (gamepad1.x && !previousX) menu.cycleParkSpot();
        previousUp = gamepad1.dpad_up;
        previousDown = gamepad1.dpad_down;
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        previousA = gamepad1.a;
        previousB = gamepad1.b;
        previousX = gamepad1.x;
        previousY = gamepad1.y;
    }

    @Override protected final AutoConfig selectedConfig() {
        return menu.isConfirmed() ? menu.selectedConfig() : AutoCatalog.UNCONFIRMED.config;
    }

    @Override protected final AutoRoutine createRoutine(AutoContext context) {
        return selectedEntry().create(context);
    }

    private AutoCatalog.Entry selectedEntry() {
        return menu.isConfirmed() ? menu.selected() : AutoCatalog.UNCONFIRMED;
    }

    @Override protected final void addSelectionTelemetry() {
        telemetry.addData("Browsing", menu.location());
        List<String> options = menu.options();
        for (int i = 0; i < options.size(); i++) {
            telemetry.addLine((i == menu.cursor() ? "> " : "  ") + options.get(i));
        }
        telemetry.addData("SELECTED AUTO", menu.selectionLabel());
        if (menu.isConfirmed()) {
            telemetry.addData("READY - Start runs", menu.selected().config.selectionLabel());
        }
        telemetry.addLine("D-pad up/down: browse | A: enter/confirm | B: back");
        telemetry.addData("Hive detection", "%s (Y to toggle)", menu.isHiveDetectionEnabled() ? "ON" : "OFF");
        if (menu.isRoutineConfirmed()) telemetry.addLine("X: cycle park spot");
        if (executionMode() == AutoContext.Mode.PATH_TEST) {
            telemetry.addLine("Path tests skip intake and shooting.");
        }
        if (menu.isRoutineConfirmed()) {
            AutoConfig config = menu.selectedConfig();
            if (config.hasHiveWait()) {
                telemetry.addData("Max hive wait", "%d s (D-pad left/right)", config.maxHiveWaitSeconds);
            } else if (config.hasPartnerWait()) {
                String label = config.alliance == Alliance.RED && config.hiveDetectionEnabled
                        ? "Partner wait with detection off" : "Partner wait at Garden";
                telemetry.addData(label, "%d s (D-pad left/right)", config.partnerWaitSeconds);
            }
            telemetry.addData("Park spot", "%s (X)", config.parkSpot.label);
        }
    }
}
