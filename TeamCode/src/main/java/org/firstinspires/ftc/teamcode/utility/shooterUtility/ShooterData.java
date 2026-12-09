package org.firstinspires.ftc.teamcode.utility.shooterUtility;

import com.arcrobotics.ftclib.util.InterpLUT;


public class ShooterData {

    //---------------- Range ----------------
    public final double MIN_DISTANCE = 0;    // inches
    public final double MAX_DISTANCE = 1000; // inches
    public final double INVALID = -2;

    private final double MIN_RPM = 1990; // 0 in. end row: 20 below the 22.6 in. row (user, 2026-12-01; was 2070 from the old table)
    private final double MAX_RPM = 2520;
    private final double MIN_ANGLE = 0.400;
    private final double MAX_ANGLE = 0.820;
    private final double MIN_SHOT_TIME = 0.50;
    private final double MAX_SHOT_TIME = 0.85;

    //---------------- Tables ----------------
    private final InterpLUT rpmLUT = new InterpLUT();
    private final InterpLUT angleLUT = new InterpLUT();
    private final InterpLUT shotTimeLUT = new InterpLUT();

    public ShooterData() {
        addRPMData();
        addAngleData();
        addShotTimeData();
        rpmLUT.createLUT();
        angleLUT.createLUT();
        shotTimeLUT.createLUT();
    }

    //---------------- Data ----------------
    // RPM and hood: the teammate's 2026-11-27 retune (git b7def4a) as measured, no +20 RPM, no blending.
    // Back in use 2026-12-01 (user).
    private void addRPMData() {
        rpmLUT.add(MIN_DISTANCE, MIN_RPM);
        rpmLUT.add(22.6, 2010); // 2030 measured, set to match 30.0 in. (user, 2026-12-01)
        rpmLUT.add(30.0, 2010); // 2070 measured, -60 (user, 2026-12-01)
        rpmLUT.add(37.3, 2065); // 2080 measured, -15 (user, 2026-12-01)
        rpmLUT.add(41.7, 2080);
        rpmLUT.add(48.5, 2150);
        rpmLUT.add(51.8, 2150);
        rpmLUT.add(65.0, 2270);
        rpmLUT.add(87.5, 2520);
        rpmLUT.add(MAX_DISTANCE, MAX_RPM);
    }

    private void addAngleData() {
        angleLUT.add(MIN_DISTANCE, MIN_ANGLE);
        angleLUT.add(22.6, 0.490);
        angleLUT.add(30.0, 0.610);
        angleLUT.add(37.3, 0.680);
        angleLUT.add(41.7, 0.710);
        angleLUT.add(48.5, 0.780);
        angleLUT.add(51.8, 0.780);
        angleLUT.add(65.0, 0.800);
        angleLUT.add(87.5, 0.820);
        angleLUT.add(MAX_DISTANCE, MAX_ANGLE);
    }

    // Smoothed 2026-11-29 from the 2026-11-19 measured table (18/27/38/50/66/80 in. = 0.50/0.50/0.65/0.70/0.80/0.85 s):
    // same ends, but the climb is spread out so it always rises and the 27-38 in. jump is gone
    private void addShotTimeData() {
        shotTimeLUT.add(MIN_DISTANCE, MIN_SHOT_TIME);
        shotTimeLUT.add(18.0, 0.50);
        shotTimeLUT.add(26.9, 0.55);
        shotTimeLUT.add(35.7, 0.61);
        shotTimeLUT.add(44.6, 0.68);
        shotTimeLUT.add(53.4, 0.73);
        shotTimeLUT.add(62.3, 0.78);
        shotTimeLUT.add(71.1, 0.82);
        shotTimeLUT.add(80.0, 0.85);
        shotTimeLUT.add(MAX_DISTANCE, MAX_SHOT_TIME);
    }

    //---------------- Lookups ----------------
    public double getRPMVal(double distance) {
        if (!inRange(distance)) return INVALID;
        return rpmLUT.get(distance);
    }

    public double getAngleVal(double distance) {
        if (!inRange(distance)) return INVALID;
        return angleLUT.get(distance);
    }

    public double getShotTimeVal(double distance) {
        if (!inRange(distance)) return INVALID;
        return shotTimeLUT.get(distance);
    }

    private boolean inRange(double distance) {
        return distance > MIN_DISTANCE && distance < MAX_DISTANCE;
    }
}
