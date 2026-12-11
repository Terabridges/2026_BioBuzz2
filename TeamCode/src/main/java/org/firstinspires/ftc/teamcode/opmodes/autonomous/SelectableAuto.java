package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.psilynx.psikit.ftc.autolog.PsiKitAutoLog;

/**
 * Driver Station entry point "Auto Select": choose a catalog routine with D-pad
 * up/down, A to enter/confirm, and B to go back before Start. Choices are organized
 * by alliance, audience/rear side, and routine. Runs real actions in COMPETITION mode.
 * Menu/lifecycle logic is inherited; strategy logic belongs in autonomous/routines.
 */
@PsiKitAutoLog(rlogPort = 5802) // rlogs to /sdcard/FIRST/PsiKit, like MainTeleOp (costs loop time; see BaseAutoOpMode)
@Autonomous(name = "Auto Select", group = "Auto")
public final class SelectableAuto extends SelectableAutoOpMode {}
