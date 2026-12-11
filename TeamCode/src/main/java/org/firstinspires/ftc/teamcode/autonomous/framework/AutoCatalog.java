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
        Entry parkOnly = new Entry(new AutoConfig("Park Only", alliance, fieldSide, start),
                false, context -> new FinishWithParkRoutine(context, new DoNothingRoutine()));
        Entry preloadPark = new Entry(new AutoConfig("Preload + Park", alliance, fieldSide, start),
                true, context -> new FinishWithParkRoutine(context, new ShootPreloadRoutine(context)));

        if (redSide == StartSide.AUDIENCE) {
            // Order since 2026-12-10: Two Tip Plus, Three Tip, then the rest as before
            entries.add(new Entry(new AutoConfig("Two Tip Plus", alliance, fieldSide, start),
                    true, context -> new TwoTipRoutine(context, true)));
            // The D-pad wait is the Hive check timeout after the Side Flower (no partner wait since 2026-12-10).
            // Red audience and Blue rear (its mirror) run the same route.
            AutoConfig threeTip = new AutoConfig("Three Tip", alliance, fieldSide, start)
                    .withMaxHiveWaitSeconds(AutoConfig.THREE_TIP_HIVE_CHECK_SECONDS);
            entries.add(new Entry(threeTip, true, ThreeTipRoutine::new));
            entries.add(parkOnly);
            entries.add(preloadPark);
            entries.add(new Entry(new AutoConfig("Two Tip", alliance, fieldSide, start),
                    true, TwoTipRoutine::new));
        } else {
            entries.add(parkOnly);
            entries.add(preloadPark);
            entries.add(new Entry(new AutoConfig("Two Tip (Delayed Start)", alliance, fieldSide, start)
                    .withMaxHiveWaitSeconds(AutoConfig.DEFAULT_HIVE_WAIT_SECONDS), true, TwoTipRoutine::new));
            entries.add(new Entry(new AutoConfig("Three Tip (Delayed Start)", alliance, fieldSide, start)
                    .withMaxHiveWaitSeconds(AutoConfig.DEFAULT_HIVE_WAIT_SECONDS), true, ThreeTipRoutine::new));
        }
    }
    private AutoCatalog() {}
}
