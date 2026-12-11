package org.firstinspires.ftc.teamcode.autonomous.framework;

import com.pedropathing.math.Pose;
import java.util.Objects;

/**
 * Settings selected before Start: routine name, alliance, starting side, and starting pose.
 * This is configuration data; sequence logic belongs in the routine and path
 * geometry belongs in a path class. Alliance and side do not automatically transform
 * coordinates; each catalog entry must supply the correct measured starting pose.
 */
public final class AutoConfig {
    public static final int DEFAULT_HIVE_WAIT_SECONDS = 1;
    /** Red audience Three Tip: max wait for audience-side tags after the Side Flower (the menu's D-pad wait). */
    public static final int THREE_TIP_HIVE_CHECK_SECONDS = 13;
    private static final int NO_WAIT = -1;
    public final String name;
    public final Alliance alliance;
    public final StartSide startSide;
    public final Pose startPose;
    public final boolean allowPoseHandoff;
    public final boolean hiveDetectionEnabled;
    public final int maxHiveWaitSeconds;
    public final int partnerWaitSeconds;
    public final ParkSpot parkSpot;

    public AutoConfig(String name, Alliance alliance, StartSide startSide, Pose startPose) {
        this(name, alliance, startSide, startPose, true);
    }

    /** Disable handoff for a placeholder pose or a diagnostic placement. */
    public AutoConfig(String name, Alliance alliance, StartSide startSide, Pose startPose,
                      boolean allowPoseHandoff) {
        this(name, alliance, startSide, startPose, allowPoseHandoff, true, NO_WAIT, NO_WAIT,
                defaultParkSpot(alliance));
    }

    /** Red parks at the bottom (audience end), Blue at the top (rear end) by default; Middle before 2026-12-10. */
    public static ParkSpot defaultParkSpot(Alliance alliance) {
        return alliance == Alliance.RED ? ParkSpot.BOTTOM : ParkSpot.TOP;
    }

    private AutoConfig(String name, Alliance alliance, StartSide startSide, Pose startPose,
                       boolean allowPoseHandoff, boolean hiveDetectionEnabled,
                       int maxHiveWaitSeconds, int partnerWaitSeconds,
                       ParkSpot parkSpot) {
        this.name = Objects.requireNonNull(name);
        this.alliance = Objects.requireNonNull(alliance);
        this.startSide = Objects.requireNonNull(startSide);
        this.startPose = Objects.requireNonNull(startPose);
        this.allowPoseHandoff = allowPoseHandoff;
        this.hiveDetectionEnabled = hiveDetectionEnabled;
        this.maxHiveWaitSeconds = maxHiveWaitSeconds;
        this.partnerWaitSeconds = partnerWaitSeconds;
        this.parkSpot = Objects.requireNonNull(parkSpot);
    }

    public boolean hasHiveWait() { return hiveDetectionEnabled && maxHiveWaitSeconds != NO_WAIT; }
    public boolean hasPartnerWait() { return partnerWaitSeconds != NO_WAIT; }

    /** Which Red route this start uses as its reference geometry and sequence. */
    public StartSide redRouteSide() {
        return alliance == Alliance.RED ? startSide : startSide.opposite();
    }

    public AutoConfig withMaxHiveWaitSeconds(int seconds) {
        if (seconds < 0) throw new IllegalArgumentException("Hive wait must be nonnegative");
        return new AutoConfig(name, alliance, startSide, startPose, allowPoseHandoff, hiveDetectionEnabled,
                seconds, partnerWaitSeconds, parkSpot);
    }

    public AutoConfig withPartnerWaitSeconds(int seconds) {
        if (seconds < 0) throw new IllegalArgumentException("Partner wait must be nonnegative");
        return new AutoConfig(name, alliance, startSide, startPose, allowPoseHandoff, hiveDetectionEnabled,
                maxHiveWaitSeconds, seconds, parkSpot);
    }

    public AutoConfig withParkSpot(ParkSpot spot) {
        return new AutoConfig(name, alliance, startSide, startPose, allowPoseHandoff, hiveDetectionEnabled,
                maxHiveWaitSeconds, partnerWaitSeconds, spot);
    }

    public AutoConfig withHiveDetectionEnabled(boolean enabled) {
        if (hiveDetectionEnabled == enabled) return this;
        return new AutoConfig(name, alliance, startSide, startPose, allowPoseHandoff, enabled,
                maxHiveWaitSeconds, partnerWaitSeconds, parkSpot);
    }

    public String selectionLabel() {
        return alliance.label + " > " + startSide.label + " > " + name;
    }
}
