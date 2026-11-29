package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.hardware.lynx.LynxModule;

import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.ftc.FtcLogTuning;

import java.util.List;

/**
 * Makes sure the hubs get one fresh bulk read per loop, and remembers when it happened.
 * For OpModes that use MANUAL bulk caching.
 *
 * With MANUAL caching, encoder positions come from the bulk read at the start of the loop, not from the
 * moment a subsystem asks for them. Anything that turns position into speed (like Shooter) needs the time
 * of that read, or loop-time jitter turns into speed error.
 *
 * Call update(hubs) once at the top of each loop, instead of clearBulkCache().
 * - PsiKit logging (@PsiKitAutoLog): before loop() runs, PsiKit sets its cycle timestamp, clears the
 *   cache, and bulk-reads every hub. Reading again here would cost a second bulk read (~6 ms) and give
 *   user code different values than the log, so this only records PsiKit's cycle timestamp.
 * - No PsiKit: this clears the cache and reads every hub itself, and records that time.
 * OpModes that don't call update() leave getReadTimeNs() at 0.
 */
public final class BulkReadClock {
    private static long readTimeNs = 0;

    private BulkReadClock() {}

    public static void update(List<LynxModule> hubs) {
        if (Logger.isRunning() && FtcLogTuning.prefetchBulkDataEachLoop) {
            // Taken right before PsiKit's clear + prefetch. Same clock in replay, so replays match.
            readTimeNs = Math.max(1, (long) (Logger.getTimestamp() * 1e9));
            return;
        }

        long startNs = System.nanoTime();
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
            hub.getBulkData(); // Always does a fresh read and fills the cache (MANUAL mode)
        }
        long endNs = System.nanoTime();
        readTimeNs = startNs + (endNs - startNs) / 2;
    }

    /**
     * Time of this loop's bulk read, in nanoseconds. Only compare it with other values from this method:
     * PsiKit's clock can have a different zero than System.nanoTime(). 0 if update() was never called.
     */
    public static long getReadTimeNs() {
        return readTimeNs;
    }

    /** Statics survive between OpModes, so call this at init to forget the last OpMode's reads. */
    public static void reset() {
        readTimeNs = 0;
    }
}
