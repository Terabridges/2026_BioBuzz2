package org.firstinspires.ftc.teamcode.utility.visionUtility;

import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.StartSide;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/** Learned ID groups on the team's HuskyLens, documented in TeamCode/doc/huskylens-tags.md. */
public final class HuskyLensHiveTags {
    public static final int TAGS_PER_CELL = 4;

    public static int firstLearnedId(Alliance alliance, StartSide side) {
        if (side == StartSide.REAR) return alliance == Alliance.BLUE ? 1 : 5;
        return alliance == Alliance.RED ? 9 : 13;
    }

    public static boolean seesCell(Vision vision, Alliance alliance, StartSide side) {
        int first = firstLearnedId(alliance, side);
        for (int id = first; id < first + TAGS_PER_CELL; id++) {
            if (vision.hasHuskyLensTag(id)) return true;
        }
        return false;
    }

    private HuskyLensHiveTags() {}
}
