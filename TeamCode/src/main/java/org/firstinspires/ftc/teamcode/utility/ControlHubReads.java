package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.psilynx.psikit.ftc.FtcLoggingSession;
import org.psilynx.psikit.ftc.HardwareMapWrapper;
import org.psilynx.psikit.ftc.autolog.PsiKitWrappedIterativeOpMode;
import org.psilynx.psikit.ftc.wrappers.MotorWrapper;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * Bulk-reads only the Control Hub each loop, not the Expansion Hub.
 *
 * Why: since 2026-12-08 every input the code uses is on the Control Hub (beam sensors, turret encoder,
 * flywheel encoder; the drive uses the Pinpoint, not its encoders). The Expansion Hub only has outputs we
 * write (front_left, back_left, transfer, the two lights), and writes don't need a read. But its bulk read
 * still cost ~3.5 ms of a ~22.6 ms loop (2026-12-08 19:28 rlog; it goes over RS485, so it's slower than the
 * Control Hub's ~2.0 ms).
 *
 * What apply() does:
 * - The Control Hub stays on MANUAL bulk caching (one read per loop, see BulkReadClock). Other hubs go to
 *   OFF, so nothing ever reads a stale cached value from them: if something does read one, it gets a fresh
 *   (slower, ~1-2 ms) read, which shows up in the loop times.
 * - PsiKit (@PsiKitAutoLog) bulk-reads every hub before each loop, from a private list it makes at start
 *   with no setting to change it. This swaps that list for the Control Hub only, with Java reflection (like
 *   DigitalModeCache). Relies on PsiKit 0.2.0 internals: PsiKitWrappedIterativeOpMode.psiKitSession and
 *   FtcLoggingSession.allHubs. If they change, it logs a warning and PsiKit reads every hub as before (no
 *   speedup, nothing breaks).
 * - PsiKit also logs every motor's encoder (and velocity) each loop, which would read the other hubs on its
 *   own. Motors on the other hubs are skipped by name (MotorWrapper's skip lists, which are static and stay
 *   set until the app restarts).
 */
public final class ControlHubReads {
    private static final String TAG = "ControlHubReads";

    private ControlHubReads() {}

    /**
     * Call once in init(). Returns the hubs to pass to BulkReadClock.update(): the Control Hub only, or every
     * hub (all on MANUAL, as before) if there's no Control Hub or nothing else to skip.
     */
    public static List<LynxModule> apply(HardwareMap map) {
        List<LynxModule> all = map.getAll(LynxModule.class);
        List<LynxModule> read = new ArrayList<>();
        for (LynxModule hub : all) {
            if (hub.isParent()) read.add(hub);
        }
        if (read.isEmpty() || read.size() == all.size()) {
            for (LynxModule hub : all) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            return all;
        }

        for (LynxModule hub : all) {
            hub.setBulkCachingMode(read.contains(hub)
                    ? LynxModule.BulkCachingMode.MANUAL : LynxModule.BulkCachingMode.OFF);
        }
        skipPsiKitMotorReadsOffHubs(map, read);
        limitPsiKitPrefetch(read);
        return read;
    }

    /** PsiKit logs encoder (and velocity) only for motors on the hubs that are read. */
    private static void skipPsiKitMotorReadsOffHubs(HardwareMap map, List<LynxModule> read) {
        try {
            HardwareMap raw = map instanceof HardwareMapWrapper ? ((HardwareMapWrapper) map).getHardwareMap() : map;
            List<String> onRead = new ArrayList<>();
            List<String> offRead = new ArrayList<>();
            for (Map.Entry<String, DcMotor> entry : raw.dcMotor.entrySet()) {
                String connection = entry.getValue().getController().getConnectionInfo();
                boolean onReadHub = false;
                for (LynxModule hub : read) {
                    if (hub.getConnectionInfo().equals(connection)) onReadHub = true;
                }
                (onReadHub ? onRead : offRead).add(entry.getKey());
            }
            MotorWrapper.Companion.setEncoderSkippedMotors(offRead.toArray(new String[0]));
            // An empty list means "every motor" to PsiKit, so turn velocity off instead
            MotorWrapper.Companion.setLogVelocity(!onRead.isEmpty());
            MotorWrapper.Companion.setVelocityLoggedMotors(onRead.toArray(new String[0]));
            RobotLog.ii(TAG, "PsiKit skips encoder/velocity logging for %s", offRead);
        } catch (RuntimeException e) {
            RobotLog.ww(TAG, "couldn't set PsiKit's motor logging: %s", e.toString());
        }
    }

    /** Swaps PsiKit's private hub list (bulk-read before each loop) for the given hubs. */
    private static boolean limitPsiKitPrefetch(List<LynxModule> read) {
        try {
            OpModeManagerImpl manager = OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getActivity());
            OpMode active = manager == null ? null : manager.getActiveOpMode();
            if (!(active instanceof PsiKitWrappedIterativeOpMode)) return false; // Not logged with PsiKit
            Field sessionField = PsiKitWrappedIterativeOpMode.class.getDeclaredField("psiKitSession");
            sessionField.setAccessible(true);
            Object session = sessionField.get(active);
            Field hubsField = FtcLoggingSession.class.getDeclaredField("allHubs");
            hubsField.setAccessible(true);
            hubsField.set(session, new ArrayList<>(read));
            RobotLog.ii(TAG, "PsiKit bulk-reads %d of the hubs", read.size());
            return true;
        } catch (ReflectiveOperationException | RuntimeException e) {
            RobotLog.ww(TAG, "couldn't limit PsiKit's bulk read (PsiKit changed?): %s", e.toString());
            return false;
        }
    }
}
