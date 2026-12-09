package org.firstinspires.ftc.teamcode.subsystems.outtake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.intake.Spinner;

/**
 * Two goBILDA RGB indicator lights. They're plugged into servo ports, and the servo position picks the color.
 */
@Configurable
public class Lights implements Subsystem {

    //---------------- Colors ----------------
    public static double OFF = 0.0;
    public static double RED = 0.280;
    public static double ORANGE = 0.333;
    public static double GREEN = 0.500;

    //---------------- Hardware ----------------
    private final Servo lightLeft;
    private final Servo lightRight;

    //---------------- Software ----------------
    private double lightLeftPos = Double.NaN;
    private boolean lightLeftChanged = false;
    private double lightRightPos = Double.NaN;
    private boolean lightRightChanged = false;

    //---------------- Constructor ----------------
    public Lights(HardwareMap map) {
        this(map.get(Servo.class, "light_left"), map.get(Servo.class, "light_right"));
    }

    private Lights(Servo lightLeft, Servo lightRight) {
        this.lightLeft = lightLeft;
        this.lightRight = lightRight;
    }

    /** Park Only can run on a drive setup that has no indicator lights. */
    public static Lights ifConfigured(HardwareMap map) {
        Servo left = map.tryGet(Servo.class, "light_left");
        Servo right = map.tryGet(Servo.class, "light_right");
        return left == null || right == null ? null : new Lights(left, right);
    }

    //---------------- Core Methods ----------------
    private void setLightLeft(double pos){
        lightLeft.setPosition(pos);
    }

    private void setLightRight(double pos){
        lightRight.setPosition(pos);
    }

    //---------------- Methods ----------------
    public static double colorForBallCount(int ballCount) {
        if (ballCount <= 0) return OFF;
        if (ballCount >= Spinner.MAX_BALLS) return GREEN;
        return ORANGE;
    }

    // Only marks a change when the color is different, so the same color isn't rewritten every loop
    public void setLightLeftPos(double pos){
        if (pos == lightLeftPos) return;
        lightLeftChanged = true;
        lightLeftPos = pos;
    }

    public void setLightRightPos(double pos){
        if (pos == lightRightPos) return;
        lightRightChanged = true;
        lightRightPos = pos;
    }

    public void setLights(double pos){
        setLightLeftPos(pos);
        setLightRightPos(pos);
    }

    //---------------- Interface Methods ----------------
    @Override
    public void init(){
        setLights(OFF);
    }

    @Override
    public void update(){
        if (lightLeftChanged){
            setLightLeft(lightLeftPos);
            lightLeftChanged = false;
        }
        if (lightRightChanged){
            setLightRight(lightRightPos);
            lightRightChanged = false;
        }
    }
}
