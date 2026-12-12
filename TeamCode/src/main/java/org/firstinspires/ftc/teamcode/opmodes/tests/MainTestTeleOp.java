package org.firstinspires.ftc.teamcode.opmodes.tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;

/** Uses the production controls so this test cannot drift from MainTeleOp. */
@Disabled
@TeleOp(name = "MainTestTeleOp", group = "Test")
public class MainTestTeleOp extends MainTeleOp {}
