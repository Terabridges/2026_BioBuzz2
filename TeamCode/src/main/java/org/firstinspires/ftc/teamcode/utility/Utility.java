package org.firstinspires.ftc.teamcode.utility;

import com.pedropathing.math.Pose;

public class Utility {

    public Utility() {
    }

    public double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}