package org.firstinspires.ftc.teamcode.utility.shooterUtility;

import com.arcrobotics.ftclib.util.InterpLUT;


public class ShooterData {

    //---------------- Range ----------------
    public final double MIN_DISTANCE = 0;    // inches
    public final double MAX_DISTANCE = 1000; // inches
    public final double INVALID = -2;

    // End rows repeat the first and last rows, so outside 12.8–87.5 in. the tables hold flat
    private final double MIN_RPM = 2070;
    private final double MAX_RPM = 2530;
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
    // Blended table (2026-11-29): the average of the 2026-11-17/21 table (git 4f81b23) and the 2026-11-27
    // retune +20 RPM (b7def4a), smoothed so RPM and hood always rise with distance. Below 22.6 in. only the
    // older table had rows, so it's used there. Not measured directly: a middle ground to test.
    private void addRPMData() {
        rpmLUT.add(MIN_DISTANCE, MIN_RPM);
        rpmLUT.add(12.8, 2070);
        rpmLUT.add(20.0, 2085);
        rpmLUT.add(28.0, 2105);
        rpmLUT.add(36.0, 2130);
        rpmLUT.add(44.0, 2170);
        rpmLUT.add(52.0, 2210);
        rpmLUT.add(60.0, 2265);
        rpmLUT.add(68.0, 2350);
        rpmLUT.add(78.0, 2465);
        rpmLUT.add(87.5, 2530);
        rpmLUT.add(MAX_DISTANCE, MAX_RPM);
    }

    private void addAngleData() {
        angleLUT.add(MIN_DISTANCE, MIN_ANGLE);
        angleLUT.add(12.8, 0.400);
        angleLUT.add(20.0, 0.468);
        angleLUT.add(28.0, 0.571);
        angleLUT.add(36.0, 0.673);
        angleLUT.add(44.0, 0.740);
        angleLUT.add(52.0, 0.769);
        angleLUT.add(60.0, 0.782);
        angleLUT.add(68.0, 0.801);
        angleLUT.add(78.0, 0.815);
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
