package org.firstinspires.ftc.teamcode.control.outtake;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;
import org.firstinspires.ftc.teamcode.subsystems.outtake.Lights;
import org.junit.Test;

/** Lights by ball count: off when empty, orange when partially loaded, green when full. */
public class OuttakeLightsTest {
    @Test public void emptyIsOff() {
        assertEquals(Lights.OFF, Lights.colorForBallCount(0), 0);
    }

    @Test public void partiallyLoadedIsOrange() {
        for (int balls = 1; balls < Spinner.MAX_BALLS; balls++) {
            assertEquals(Lights.ORANGE, Lights.colorForBallCount(balls), 0);
        }
    }

    @Test public void fullIsGreen() {
        assertEquals(Lights.GREEN, Lights.colorForBallCount(Spinner.MAX_BALLS), 0);
    }
}
