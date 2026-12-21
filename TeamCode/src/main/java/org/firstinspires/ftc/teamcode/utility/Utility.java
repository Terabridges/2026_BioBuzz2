package org.firstinspires.ftc.teamcode.utility;

import com.pedropathing.math.Pose;

public class Utility {

    public Utility() {
    }

    public double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    public boolean checksVerticalIntersection(Pose start, Pose control, Pose end, Pose segmentStart, Pose segmentEnd) {
        double x1 = start.x();
        double y1 = start.y();
        double cx = control.x();
        double cy = control.y();
        double x2 = end.x();
        double y2 = end.y();

        double x3 = segmentStart.x();
        double y3 = segmentStart.y();
        double y4 = segmentEnd.y();

        double A = x1 - 2 * cx + x2;
        double B = 2 * (cx - x1);
        double C = x1 - x3;

        double discriminant = (B * B) - (4 * A * C);

        if (discriminant < 0) return false;

        if (Math.abs(A) < 1e-6) {
            if (Math.abs(B) > 1e-6) {
                double t = -C / B;
                return verifyVerticalBounds(t, y1, cy, y2, y3, y4);
            }
            return false;
        }

        double t1 = (-B + Math.sqrt(discriminant)) / (2 * A);
        double t2 = (-B - Math.sqrt(discriminant)) / (2 * A);

        return verifyVerticalBounds(t1, y1, cy, y2, y3, y4) ||
                verifyVerticalBounds(t2, y1, cy, y2, y3, y4);
    }

    private static boolean verifyVerticalBounds(
            double t, double y1, double cy, double y2, double y3, double y4) {

        if (t < 0 || t > 1) return false;

        double intersectY = y1 + t * (2 * cy - 2 * y1) + (t * t) * (y1 - 2 * cy + y2);

        double minY = Math.min(y3, y4);
        double maxY = Math.max(y3, y4);

        return intersectY >= minY && intersectY <= maxY;
    }
}