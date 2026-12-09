package org.firstinspires.ftc.teamcode.autonomous.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.autonomous.framework.Alliance;
import org.firstinspires.ftc.teamcode.autonomous.framework.ParkSpot;
import org.firstinspires.ftc.teamcode.config.RobotGeometry;

/**
 * Routes to the chosen spot along the alliance Loading Zone. Only part of the robot
 * has to be in the zone, so BOTTOM and TOP leave most of the zone free for our partner.
 *
 * At BOTTOM or TOP the rest of the zone is treated as holding a partner robot. When the
 * direct route would hit it (we start on its side of the zone), the route curves out past
 * the partner to an entry point level with our spot, then slides straight in toward the
 * wall already facing the park heading. Planning is done in the Red frame; Blue rotates
 * in and out of it.
 */
public final class ParkPaths {
    /**
     * How far the robot reaches into the zone along its length at BOTTOM and TOP.
     * The x overlap comes from FieldPoses.RED_PARK (about 6.6 in).
     */
    public static final double PARK_ZONE_OVERLAP_INCHES = 5.0;
    /** Assumed partner robot: an 18 in. square against the side wall. */
    public static final double PARTNER_SIZE_INCHES = 18.0;
    /** Space left between our parked robot and the assumed partner. */
    public static final double PARTNER_GAP_INCHES = 2.0;
    /** Minimum clearance from the partner while driving (must stay below the gap). */
    public static final double PARTNER_CLEARANCE_INCHES = 1.0;
    /** Extra room past the partner's corner at the entry point. */
    private static final double ENTRY_MARGIN_INCHES = 2.0;
    /** How far past the entry point the curve's last control point sits, to arrive level. */
    private static final double ENTRY_LEAD_INCHES = 8.0;
    private static final double SWING_STEP_INCHES = 2.0;
    private static final int SWING_ATTEMPTS = 15;
    private static final int COLLISION_SAMPLES = 200;

    private static final Pose RED_SIDE_FLOWER_CLEARANCE = new Pose(36, 60);

    /**
     * A planned park route. The curve turns the robot from its start heading to the park
     * heading. If {@link #slides}, the curve ends at an entry point and a straight slide at
     * the park heading finishes the route; otherwise the curve ends at the park pose.
     */
    public static final class Plan {
        /** Bezier points: start, control points, then the park pose or the entry point. */
        public final List<Pose> curve;
        public final Pose park;
        public final boolean slides;
        /** Partner box {minX, minY, maxX, maxY} in field inches, or null at MIDDLE. */
        public final double[] partner;
        /** False if no tried route cleared the partner (the widest one is used). */
        public final boolean clear;

        Plan(List<Pose> curve, Pose park, boolean slides, double[] partner, boolean clear) {
            this.curve = Collections.unmodifiableList(curve);
            this.park = park;
            this.slides = slides;
            this.partner = partner;
            this.clear = clear;
        }

        public Pose start() { return curve.get(0); }

        /** Robot center and heading {x, y, heading} along the whole route, for checks and plots. */
        public List<double[]> sample(int perPiece) {
            List<double[]> out = new ArrayList<>();
            double startHeading = start().heading();
            double turn = angleError(startHeading, park.heading());
            for (int i = 0; i <= perPiece; i++) {
                double t = (double) i / perPiece;
                double[] p = bezier(curve, t);
                out.add(new double[] {p[0], p[1], startHeading + turn * t});
            }
            if (slides) {
                Pose entry = curve.get(curve.size() - 1);
                for (int i = 1; i <= perPiece; i++) {
                    double t = (double) i / perPiece;
                    out.add(new double[] {entry.x() + (park.x() - entry.x()) * t,
                            entry.y() + (park.y() - entry.y()) * t, park.heading()});
                }
            }
            return out;
        }
    }

    /**
     * Robot-center park pose. BOTTOM/TOP are field directions (audience/rear), not mirrored
     * per alliance. The park heading is ±90°, so the robot's length runs along the zone.
     */
    public static Pose parkPose(Alliance alliance, ParkSpot spot) {
        Pose center = alliance == Alliance.RED ? FieldPoses.RED_PARK : FieldPoses.BLUE_PARK;
        double endOffset = FieldLandmarks.LOADING_ZONE_WIDTH_INCHES / 2
                - PARK_ZONE_OVERLAP_INCHES + RobotGeometry.robotHalfLength;
        double y = center.y();
        if (spot == ParkSpot.BOTTOM) y -= endOffset;
        else if (spot == ParkSpot.TOP) y += endOffset;
        return new Pose(center.x(), y, center.heading());
    }

    public static Plan plan(Pose start, Alliance alliance, ParkSpot spot) {
        // Blue is a 180° rotation of Red, so a field-direction spot swaps ends in the Red frame.
        ParkSpot redSpot = alliance == Alliance.RED ? spot : mirrored(spot);
        Pose redStart = FieldPoses.forAlliance(start, alliance);
        Pose park = parkPose(Alliance.RED, redSpot);
        double[] partner = redPartnerBox(park, redSpot);

        List<Pose> direct = new ArrayList<>();
        direct.add(redStart);
        // Approach from infield to give the side Flower room on the long crossing.
        if (crossesField(redStart)) direct.add(RED_SIDE_FLOWER_CLEARANCE);
        direct.add(park);
        Plan redPlan = new Plan(direct, park, false, partner, true);

        if (partner != null && hitsBox(redPlan, partner)) {
            redPlan = swingAround(redStart, park, partner, redSpot);
        }
        return alliance == Alliance.RED ? redPlan : toBlue(redPlan, start);
    }

    public static void followFromCurrentPose(Follower follower, Alliance alliance, ParkSpot spot) {
        Pose current = follower.pose();
        Plan plan = plan(current, alliance, spot);
        Pose park = plan.park;
        if (current.distance(park) < 1e-6) {
            follower.stop();
            return;
        }
        Path first = plan.curve.size() == 2
                ? Paths.line(current, plan.curve.get(1)).linear(current, park)
                : Paths.curve(plan.curve.toArray(new Pose[0])).linear(current, park);
        if (!plan.slides) {
            follower.follow(first);
        } else {
            Pose entry = plan.curve.get(plan.curve.size() - 1);
            follower.follow(Paths.path(first, Paths.line(entry, park).constant(park)));
        }
    }

    private static boolean crossesField(Pose redStart) {
        return redStart.y() < FieldLandmarks.FIELD_CENTER_INCHES;
    }

    /**
     * Curve out past the partner, then slide in beside it. The entry point is level with
     * the park pose and far enough out that the robot clears the partner at any heading.
     * Starting past the partner's far end (crossing the zone), the curve first swings out
     * at that end, pushed farther out until the whole route clears. Starting on our side
     * of the partner, the curve only lines up with the entry point.
     */
    private static Plan swingAround(Pose start, Pose park, double[] partner, ParkSpot redSpot) {
        double approachEndY = redSpot == ParkSpot.BOTTOM ? partner[3] : partner[1];
        boolean pastPartner = redSpot == ParkSpot.BOTTOM ? start.y() > partner[1] : start.y() < partner[3];
        double halfDiagonal = Math.hypot(RobotGeometry.robotHalfWidth, RobotGeometry.robotHalfLength);
        double entryX = partner[2] + PARTNER_CLEARANCE_INCHES + halfDiagonal + ENTRY_MARGIN_INCHES;
        Pose entry = new Pose(entryX, park.y());
        double swingX = entryX;
        Plan plan = null;
        for (int attempt = 0; attempt < SWING_ATTEMPTS; attempt++) {
            List<Pose> curve = new ArrayList<>();
            curve.add(start);
            if (crossesField(start)) curve.add(RED_SIDE_FLOWER_CLEARANCE);
            if (pastPartner) curve.add(new Pose(swingX, approachEndY));
            curve.add(new Pose(entryX + ENTRY_LEAD_INCHES, park.y()));
            curve.add(entry);
            plan = new Plan(curve, park, true, partner, true);
            if (!hitsBox(plan, partner)) return plan;
            swingX += SWING_STEP_INCHES;
        }
        return new Plan(plan.curve, park, true, partner, false);
    }

    /** Partner box in the Red frame: the rest of the zone past our robot, against the wall. */
    private static double[] redPartnerBox(Pose park, ParkSpot redSpot) {
        if (redSpot == ParkSpot.MIDDLE) return null;
        double minX = 0;
        double maxX = PARTNER_SIZE_INCHES;
        if (redSpot == ParkSpot.BOTTOM) {
            double minY = park.y() + RobotGeometry.robotHalfLength + PARTNER_GAP_INCHES;
            return new double[] {minX, minY, maxX, minY + PARTNER_SIZE_INCHES};
        }
        double maxY = park.y() - RobotGeometry.robotHalfLength - PARTNER_GAP_INCHES;
        return new double[] {minX, maxY - PARTNER_SIZE_INCHES, maxX, maxY};
    }

    private static ParkSpot mirrored(ParkSpot spot) {
        if (spot == ParkSpot.BOTTOM) return ParkSpot.TOP;
        if (spot == ParkSpot.TOP) return ParkSpot.BOTTOM;
        return spot;
    }

    private static Plan toBlue(Plan red, Pose blueStart) {
        List<Pose> curve = new ArrayList<>();
        curve.add(blueStart);
        for (int i = 1; i < red.curve.size(); i++) {
            curve.add(FieldPoses.rotateForOppositeAlliance(red.curve.get(i)));
        }
        double[] partner = null;
        if (red.partner != null) {
            double size = FieldLandmarks.FIELD_SIZE_INCHES;
            partner = new double[] {size - red.partner[2], size - red.partner[3],
                    size - red.partner[0], size - red.partner[1]};
        }
        return new Plan(curve, FieldPoses.rotateForOppositeAlliance(red.park), red.slides,
                partner, red.clear);
    }

    // ---------------- Geometry ----------------

    /** Tests the robot footprint along the route against the box grown by the clearance. */
    private static boolean hitsBox(Plan plan, double[] box) {
        double[] grown = {box[0] - PARTNER_CLEARANCE_INCHES, box[1] - PARTNER_CLEARANCE_INCHES,
                box[2] + PARTNER_CLEARANCE_INCHES, box[3] + PARTNER_CLEARANCE_INCHES};
        for (double[] p : plan.sample(COLLISION_SAMPLES)) {
            if (footprintHits(p[0], p[1], p[2], grown)) return true;
        }
        return false;
    }

    /** Point on the Bezier curve at t (de Casteljau). */
    public static double[] bezier(List<Pose> points, double t) {
        int n = points.size();
        double[] xs = new double[n];
        double[] ys = new double[n];
        for (int i = 0; i < n; i++) {
            xs[i] = points.get(i).x();
            ys[i] = points.get(i).y();
        }
        for (int level = n - 1; level > 0; level--) {
            for (int i = 0; i < level; i++) {
                xs[i] = xs[i] + (xs[i + 1] - xs[i]) * t;
                ys[i] = ys[i] + (ys[i + 1] - ys[i]) * t;
            }
        }
        return new double[] {xs[0], ys[0]};
    }

    /** Shortest signed turn from a to b, matching Pedro's linear heading interpolation. */
    public static double angleError(double a, double b) {
        double e = (b - a) % (2 * Math.PI);
        if (e > Math.PI) e -= 2 * Math.PI;
        if (e < -Math.PI) e += 2 * Math.PI;
        return e;
    }

    /** Separating-axis test: robot rectangle (length along heading) vs axis-aligned box. */
    private static boolean footprintHits(double cx, double cy, double heading, double[] box) {
        double hl = RobotGeometry.robotHalfLength;
        double hw = RobotGeometry.robotHalfWidth;
        double c = Math.cos(heading);
        double s = Math.sin(heading);
        double bx = (box[0] + box[2]) / 2;
        double by = (box[1] + box[3]) / 2;
        double bhx = (box[2] - box[0]) / 2;
        double bhy = (box[3] - box[1]) / 2;
        double dx = cx - bx;
        double dy = cy - by;
        if (Math.abs(dx) > Math.abs(c) * hl + Math.abs(s) * hw + bhx) return false;
        if (Math.abs(dy) > Math.abs(s) * hl + Math.abs(c) * hw + bhy) return false;
        if (Math.abs(dx * c + dy * s) > hl + Math.abs(c) * bhx + Math.abs(s) * bhy) return false;
        return !(Math.abs(-dx * s + dy * c) > hw + Math.abs(s) * bhx + Math.abs(c) * bhy);
    }

    private ParkPaths() {}
}
