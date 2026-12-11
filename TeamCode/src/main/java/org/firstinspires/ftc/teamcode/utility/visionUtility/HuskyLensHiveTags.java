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

    /** Field tag number for the original training, or -1 for an unmapped learned ID. */
    public static int officialId(int learnedId) {
        if (learnedId >= 1 && learnedId <= 4) return learnedId + 41;
        if (learnedId >= 5 && learnedId <= 16) return learnedId + 25;
        return -1;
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
