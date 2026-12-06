package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.hardware.lynx.LynxDigitalChannelController;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.LastKnown;
import com.qualcomm.robotcore.util.RobotLog;

import java.lang.reflect.Field;

/**
 * Stops the SDK from re-asking the hubs for each digital pin's mode twice a second.
 *
 * The problem (seen in the 2026-12-05 rlogs as a ~2 ms beam sensor read every ~0.5 s per sensor):
 * DigitalChannel.getState() first checks whether the pin is an input or an output
 * (LynxDigitalChannelController.getDigitalChannelMode). The SDK remembers the mode in a LastKnown<Mode> per
 * pin, but LastKnown values expire after 500 ms (its default msFreshness). After that it sends the hub a
 * separate LynxGetDIODirectionCommand (~2 ms) even though our pins are set to INPUT once and never change.
 * The state itself comes from the bulk read, so the mode check is the only expensive part.
 *
 * The fix: there is no public setting, so this uses Java reflection to set msFreshness to infinity on every
 * pin's remembered mode, on every hub. The mode is then still learned once (from setMode or one hub query)
 * and the SDK still forgets it when a hub reconnects (it calls invalidate(), which this doesn't change), but
 * it no longer expires on a timer. This also speeds up PsiKit's logging reads of the same pins.
 *
 * Relies on SDK internals (checked against FTC SDK 12.0.0): the private field LynxDigitalChannelController.pins,
 * each PinProperties.lastKnownMode, and LastKnown.msFreshness. If a future SDK renames them, apply() logs a
 * warning and returns -1 and everything works as before (with the spikes back). Don't use this on pins that
 * switch between input and output while an OpMode runs.
 */
public final class DigitalModeCache {
    private static final String TAG = "DigitalModeCache";

    private DigitalModeCache() {}

    /** Returns how many pins were changed, or -1 if the SDK internals weren't found. Safe to call again. */
    public static int apply(HardwareMap map) {
        int changed = 0;
        try {
            Field pinsField = LynxDigitalChannelController.class.getDeclaredField("pins");
            pinsField.setAccessible(true);
            Field freshnessField = LastKnown.class.getDeclaredField("msFreshness");
            freshnessField.setAccessible(true);
            Field modeField = null;

            for (LynxDigitalChannelController controller : map.getAll(LynxDigitalChannelController.class)) {
                Object[] pins = (Object[]) pinsField.get(controller);
                if (pins == null) continue;
                for (Object pin : pins) {
                    if (pin == null) continue;
                    if (modeField == null) {
                        modeField = pin.getClass().getDeclaredField("lastKnownMode");
                        modeField.setAccessible(true);
                    }
                    Object mode = modeField.get(pin);
                    if (mode instanceof LastKnown) {
                        freshnessField.setDouble(mode, Double.POSITIVE_INFINITY);
                        changed++;
                    }
                }
            }
            RobotLog.ii(TAG, "digital pin mode cache set to never expire on %d pins", changed);
            return changed;
        } catch (ReflectiveOperationException | RuntimeException e) {
            RobotLog.ww(TAG, "couldn't change the digital pin mode cache (SDK changed?): %s", e.toString());
            return -1;
        }
    }
}
