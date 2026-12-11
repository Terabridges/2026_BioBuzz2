package org.firstinspires.ftc.teamcode.utility.shooterUtility;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Finds each ball leaving the shooter from the flywheel RPM alone (no hardware calls), so the logs show what
 * speed each ball left at. A ball grabbing the flywheel pulls the reading down ~150-190 RPM over ~120 ms
 * (2026-11-29 and 12-06 logs), while holding speed it wobbles ~±17-25.
 *
 * <p>A shot is the RPM falling more than dropRPM below the highest reading of the last lookbackMs. Its exit RPM
 * is that highest reading: the speed right before the fall started. (Being a maximum of noisy readings, it
 * reads ~15-25 RPM high; the spread between shots is what matters.)
 *
 * <p>After a shot, the next one is only found once the RPM has risen rearmRiseRPM above its lowest point
 * since. A ball that hits while the RPM is still falling from the one before merges into that shot, so a
 * burst with fewer shots than balls means balls were stacking up.
 */
@Configurable
public class ShotDetector {

    public static double dropRPM = 80;      // ~3-4x the holding-speed noise, about half a ball's dip
    public static double lookbackMs = 150;  // a ball's fall takes ~120 ms
    public static double rearmRiseRPM = 30; // recovering, not just noise, before looking for the next ball

    private static final int HISTORY = 16; // 150 ms at the fastest sampling (minSampleMs 15) is ~10 samples
    private final long[] sampleTimeNs = new long[HISTORY];
    private final double[] sampleRPM = new double[HISTORY];
    private int sampleCount = 0;
    private int newest = -1;
    private boolean armed = true;
    private double lowestSinceShot;

    /** Forget all samples (flywheel off). */
    public void reset() {
        sampleCount = 0;
        armed = true;
    }

    /**
     * Adds one new RPM sample. Returns the exit RPM if this sample completes a shot, otherwise NaN.
     * With watching false the sample is only remembered (for the lookback once feeding starts).
     */
    public double addSample(long nowNs, double rpm, boolean watching) {
        newest = (newest + 1) % HISTORY;
        sampleTimeNs[newest] = nowNs;
        sampleRPM[newest] = rpm;
        sampleCount = Math.min(sampleCount + 1, HISTORY);

        if (!armed) {
            lowestSinceShot = Math.min(lowestSinceShot, rpm);
            if (watching && rpm - lowestSinceShot < rearmRiseRPM) return Double.NaN;
            armed = true;
            sampleCount = 1; // Look back only from here, or the fall already counted would count again
            return Double.NaN;
        }
        if (!watching) return Double.NaN;

        double highest = recentHighest(nowNs);
        if (highest - rpm <= dropRPM) return Double.NaN;
        armed = false;
        lowestSinceShot = rpm;
        return highest;
    }

    private double recentHighest(long nowNs) {
        long lookbackNs = (long) (lookbackMs * 1_000_000.0);
        double highest = sampleRPM[newest];
        for (int back = 1; back < sampleCount; back++) {
            int idx = (newest - back + HISTORY) % HISTORY;
            if (nowNs - sampleTimeNs[idx] > lookbackNs) break;
            highest = Math.max(highest, sampleRPM[idx]);
        }
        return highest;
    }
}
