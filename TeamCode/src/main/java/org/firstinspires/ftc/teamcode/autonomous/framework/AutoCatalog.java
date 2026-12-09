package org.firstinspires.ftc.teamcode.autonomous.framework;

import com.pedropathing.math.Pose;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Objects;
import java.util.function.Function;
import org.firstinspires.ftc.teamcode.autonomous.paths.FieldPoses;
import org.firstinspires.ftc.teamcode.autonomous.routines.*;

/**
 - Register each strategy once; Auto Select and Auto Path Test use this same list.
 - Entries are grouped by alliance and starting side using their AutoConfig fields.
 - An entry pairs its configuration with a factory that creates a fresh routine.
 - Set requiresRobot to true when the routine uses mechanism actions.
 - Competition initializes Robot at Start when the selected entry needs it.
 */
public final class AutoCatalog {
    private static final int DEFAULT_HIVE_WAIT_SECONDS = 5;
    public static final class Entry {
        public final AutoConfig config;
        public final boolean requiresRobot;
        private final Function<AutoContext, AutoRoutine> factory;

        public Entry(AutoConfig config, boolean requiresRobot,
                     Function<AutoContext, AutoRoutine> factory) {
            this.config = Objects.requireNonNull(config);
            this.requiresRobot = requiresRobot;
            this.factory = Objects.requireNonNull(factory);
        }
        public AutoRoutine create(AutoContext context) {
            return Objects.requireNonNull(factory.apply(context), "Routine factory returned null");
        }
    }

    public static final Entry UNCONFIRMED = new Entry(
            new AutoConfig("No auto selected", Alliance.BLUE, StartSide.AUDIENCE,
                    FieldPoses.BLUE_AUDIENCE_START, false),
            false, context -> new DoNothingRoutine());

    public static final List<Entry> ENTRIES = buildEntries();

    private static List<Entry> buildEntries() {
        List<Entry> entries = new ArrayList<>();
        for (Alliance alliance : Alliance.values()) {
            addRoutes(entries, alliance, StartSide.AUDIENCE, FieldPoses.RED_AUDIENCE_START);
            addRoutes(entries, alliance, StartSide.REAR, FieldPoses.RED_REAR_START);
        }
        return Collections.unmodifiableList(entries);
    }

    private static void addRoutes(List<Entry> entries, Alliance alliance, StartSide redSide, Pose redStart) {
        StartSide fieldSide = alliance == Alliance.RED ? redSide : redSide.opposite();
        Pose start = FieldPoses.forAlliance(redStart, alliance);
        entries.add(new Entry(new AutoConfig("Park Only", alliance, fieldSide, start),
                false, context -> new FinishWithParkRoutine(context, new DoNothingRoutine())));
        entries.add(new Entry(new AutoConfig("Preload + Park", alliance, fieldSide, start),
                true, context -> new FinishWithParkRoutine(context, new ShootPreloadRoutine(context))));

        if (redSide == StartSide.AUDIENCE) {
            entries.add(new Entry(new AutoConfig("Two Tip", alliance, fieldSide, start),
                    true, TwoTipRoutine::new));
            entries.add(new Entry(new AutoConfig("Two Tip Plus", alliance, fieldSide, start),
                    true, context -> new TwoTipRoutine(context, true)));
            AutoConfig threeTip = new AutoConfig("Three Tip", alliance, fieldSide, start);
            if (alliance == Alliance.BLUE) threeTip = threeTip.withPartnerWaitSeconds(4);
            entries.add(new Entry(threeTip, true, ThreeTipRoutine::new));
        } else {
            entries.add(new Entry(new AutoConfig("Two Tip (Delayed Start)", alliance, fieldSide, start)
                    .withMaxHiveWaitSeconds(DEFAULT_HIVE_WAIT_SECONDS), true, TwoTipRoutine::new));
            entries.add(new Entry(new AutoConfig("Three Tip (Delayed Start)", alliance, fieldSide, start)
                    .withMaxHiveWaitSeconds(DEFAULT_HIVE_WAIT_SECONDS), true, ThreeTipRoutine::new));
        }
    }
    private AutoCatalog() {}
}
