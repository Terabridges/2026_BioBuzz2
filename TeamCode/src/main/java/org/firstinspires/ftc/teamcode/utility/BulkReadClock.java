package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.hardware.lynx.LynxModule;

import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.ftc.FtcLogTuning;

import java.util.List;

/**
 * Makes sure the hubs get one fresh bulk read per loop, and remembers when each hub's read started.
 * For OpModes that use MANUAL bulk caching.
 *
 * With MANUAL caching, encoder positions come from the bulk read at the start of the loop, not from the
 * moment a subsystem asks for them. Anything that turns position into speed (like Shooter) needs the time
 * of that read, or loop-time jitter turns into speed error.
 *
 * Which time: the hub copies its encoder counts when it handles the read command, early in the read (the
 * request is short; most of the ~2 ms is the reply coming back and our thread waking up). So the time right
 * before a hub's read is a steady offset from the real moment, and steady offsets cancel in Δposition/Δtime.
 * The middle or end of the read moves with the reply's timing, and with several hubs the middle of all the
 * reads can land after one hub's counts were already taken (autos did this until 2026-12-06: ~2.8 ms in,
 * during the Expansion Hub's read, so its 0.5–2 ms timing swings went into the flywheel RPM).
 * The Control Hub's internal serial link doesn't timestamp received data (the SDK's RobotUsbDeviceTty
 * clears it), so there's no hardware time to use instead.
 *
 * Call update(hubs) once at the top of each loop, instead of clearBulkCache().
 * - PsiKit logging (@PsiKitAutoLog): before loop() runs, PsiKit sets its cycle timestamp, clears the
 *   cache, and bulk-reads its hubs in hardwareMap.getAll() order (Control Hub first; since 2026-12-08
 *   ControlHubReads limits it to the Control Hub in MainTeleOp and the autos). Reading again here would cost a second bulk read (~6 ms) and give
 *   user code different values than the log, so every hub gets PsiKit's cycle timestamp. That is right
 *   before the first hub's read; later hubs start ~2 ms after it.
 * - No PsiKit: this clears and reads each hub itself and records the time right before each one.
 * OpModes that don't call update() leave the times at 0.
 */
public final class BulkReadClock {
    private static long readTimeNs = 0;
    private static LynxModule[] stampedHubs = new LynxModule[0];
    private static long[] hubReadNs = new long[0];

    private BulkReadClock() {}

    public static void update(List<LynxModule> hubs) {
        if (stampedHubs.length != hubs.size()) {
            stampedHubs = new LynxModule[hubs.size()];
            hubReadNs = new long[hubs.size()];
        }

        if (Logger.isRunning() && FtcLogTuning.prefetchBulkDataEachLoop) {
            // Taken right before PsiKit's clear + prefetch. Same clock in replay, so replays match.
            readTimeNs = Math.max(1, (long) (Logger.getTimestamp() * 1e9));
            for (int i = 0; i < hubs.size(); i++) {
                stampedHubs[i] = hubs.get(i);
                hubReadNs[i] = readTimeNs;
            }
            return;
        }

        for (int i = 0; i < hubs.size(); i++) {
            LynxModule hub = hubs.get(i);
            hub.clearBulkCache();
            long startNs = System.nanoTime();
            hub.getBulkData(); // Always does a fresh read and fills the cache (MANUAL mode)
            stampedHubs[i] = hub;
            hubReadNs[i] = startNs;
            if (i == 0) readTimeNs = startNs;
        }
    }

    /**
     * Time right before this loop's first hub read, in nanoseconds. Only compare it with other values from
     * this class: PsiKit's clock can have a different zero than System.nanoTime(). 0 if update() was never
     * called.
     */
    public static long getReadTimeNs() {
        return readTimeNs;
    }

    /**
     * Time right before this hub's read this loop (see the class notes for PsiKit). Falls back to
     * getReadTimeNs() if the hub is null or wasn't in the last update().
     */
    public static long getReadTimeNs(LynxModule hub) {
        if (hub != null) {
            for (int i = 0; i < stampedHubs.length; i++) {
                if (stampedHubs[i] == hub) return hubReadNs[i];
            }
        }
        return readTimeNs;
    }

    /** Statics survive between OpModes, so call this at init to forget the last OpMode's reads. */
    public static void reset() {
        readTimeNs = 0;
        stampedHubs = new LynxModule[0];
        hubReadNs = new long[0];
    }
}
