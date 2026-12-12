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
 * wall already facing the park heading. Every route must also stay clear of the Hive frame.
 * Planning is done in the Red frame; Blue rotates in and out of it.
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
    /**
     * Minimum clearance from the nominal Hive frame (FieldLandmarks, 49.46 x 38.95 in.) while driving.
     * 2026-12-12 Blue Two Tip Plus rlogs (09:33, 09:36): the park to Top hit the frame corner both runs
     * at ~35-43 in/s while turning ~130 deg/s, with only 1.2-1.3 in. of nominal clearance by odometry
     * (0.6 in. planned), so the real frame reaches past the nominal box.
     */
    public static final double HIVE_FRAME_CLEARANCE_INCHES = 4.0;
    /** Extra room past the partner's corner at the entry point. */
    private static final double ENTRY_MARGIN_INCHES = 2.0;
    /**
     * How far past the entry point the curve's second-to-last control point sits, tried in this order.
     * 8 arrives level with the slide; shorter leads keep the curve (and the turning robot) farther from
     * the Hive frame. 0 = no lead point: the curve comes straight at the entry point.
     */
    private static final double[] ENTRY_LEADS_INCHES = {8.0, 4.0, 0.0};
    /**
     * Path completion (by distance) at which the robot reaches the park heading, tried in this order.
     * 1 turns over the whole first curve; 0.5 finishes the turn halfway, before the tight spots near
     * the Hive frame (a rotating robot sweeps its half-diagonal, ~11.2 in.).
     */
    private static final double[] TURN_ENDS = {1.0, 0.5};
    private static final double SWING_STEP_INCHES = 2.0;
    private static final int SWING_ATTEMPTS = 15;
    private static final int COLLISION_SAMPLES = 200;

    private static final Pose RED_SIDE_FLOWER_CLEARANCE = new Pose(36, 60);
    /** Nominal Hive frame {minX, minY, maxX, maxY}; the same in the Red and Blue frames. */
    private static final double[] HIVE_FRAME = {
            FieldLandmarks.FIELD_CENTER_INCHES - FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2,
            FieldLandmarks.FIELD_CENTER_INCHES - FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2,
            FieldLandmarks.FIELD_CENTER_INCHES + FieldLandmarks.HIVE_FRAME_WIDTH_INCHES / 2,
            FieldLandmarks.FIELD_CENTER_INCHES + FieldLandmarks.HIVE_FRAME_DEPTH_INCHES / 2};

    /**
     * A planned park route. The curve turns the robot from its start heading to the park
     * heading, finishing at {@link #turnEnd} of the curve's length. If {@link #slides}, the curve
     * ends at an entry point and a straight slide at the park heading finishes the route;
     * otherwise the curve ends at the park pose.
     */
    public static final class Plan {
        /** Bezier points: start, control points, then the park pose or the entry point. */
        public final List<Pose> curve;
        public final Pose park;
        public final boolean slides;
        /** Partner box {minX, minY, maxX, maxY} in field inches, or null at MIDDLE. */
        public final double[] partner;
        /** Fraction of the curve's length (0-1] at which the turn to the park heading is done. */
        public final double turnEnd;
        /**
         * False if no tried route cleared both the partner and the Hive frame (then the best one
         * is used: one that clears the partner if any does, with the most room).
         */
        public final boolean clear;

        Plan(List<Pose> curve, Pose park, boolean slides, double[] partner, double turnEnd, boolean clear) {
            this.curve = Collections.unmodifiableList(curve);
            this.park = park;
            this.slides = slides;
            this.partner = partner;
            this.turnEnd = turnEnd;
            this.clear = clear;
        }

        public Pose start() { return curve.get(0); }

        /**
         * Robot center and heading {x, y, heading} along the whole route, for checks and plots.
         * The heading follows Pedro's linear interpolation, which goes by distance along the
         * curve: with {@link #turnEnd} below 1 (a piecewise heading), the turn runs over the
         * curve parameter up to where that fraction of the length is reached.
         */
        public List<double[]> sample(int perPiece) {
            double[][] points = new double[perPiece + 1][];
            double[] length = new double[perPiece + 1];
            for (int i = 0; i <= perPiece; i++) {
                points[i] = bezier(curve, (double) i / perPiece);
                if (i > 0) {
                    length[i] = length[i - 1] + Math.hypot(points[i][0] - points[i - 1][0],
                            points[i][1] - points[i - 1][1]);
                }
            }
            double total = length[perPiece];
            double turnEndT = turnEnd >= 1 ? 1 : parameterAtLength(length, total * turnEnd);

            List<double[]> out = new ArrayList<>();
            double startHeading = start().heading();
            double turn = angleError(startHeading, park.heading());
            for (int i = 0; i <= perPiece; i++) {
                double t = (double) i / perPiece;
                double turned = t >= turnEndT ? 1 : completionAt(length, t / turnEndT);
                out.add(new double[] {points[i][0], points[i][1], startHeading + turn * turned});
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

    /**
     * Tries the direct route, then (at BOTTOM/TOP) the swing around the partner with shorter entry
     * leads, each turning over the whole curve and then finishing the turn halfway. Uses the first
     * that clears the partner and the Hive frame.
     */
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

        Plan best = null;
        for (double turnEnd : TURN_ENDS) {
            Plan plan = new Plan(direct, park, false, partner, turnEnd, true);
            if (clearsAll(plan)) return forAlliance(plan, alliance, start);
            best = better(best, plan);
        }
        if (partner != null) {
            for (double lead : ENTRY_LEADS_INCHES) {
                for (double turnEnd : TURN_ENDS) {
                    Plan plan = swingAround(redStart, park, partner, redSpot, lead, turnEnd);
                    if (clearsAll(plan)) return forAlliance(plan, alliance, start);
                    best = better(best, plan);
                }
            }
        }
        Plan fallback = new Plan(new ArrayList<>(best.curve), best.park, best.slides, best.partner,
                best.turnEnd, false);
        return forAlliance(fallback, alliance, start);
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
                ? Paths.line(current, plan.curve.get(1)).linear(current, park, plan.turnEnd)
                : Paths.curve(plan.curve.toArray(new Pose[0])).linear(current, park, plan.turnEnd);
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
     * at that end, pushed farther out until it clears the partner. Starting on our side
     * of the partner, the curve only lines up with the entry point. {@code lead} 0 leaves
     * out the lead point (see ENTRY_LEADS_INCHES).
     */
    private static Plan swingAround(Pose start, Pose park, double[] partner, ParkSpot redSpot,
                                    double lead, double turnEnd) {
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
            if (lead > 0) curve.add(new Pose(entryX + lead, park.y()));
            curve.add(entry);
            plan = new Plan(curve, park, true, partner, turnEnd, true);
            if (clearance(plan, partner, PARTNER_CLEARANCE_INCHES) >= 0) return plan;
            swingX += SWING_STEP_INCHES;
        }
        return plan;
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

    private static Plan forAlliance(Plan red, Alliance alliance, Pose start) {
        return alliance == Alliance.RED ? red : toBlue(red, start);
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
                partner, red.turnEnd, red.clear);
    }

    // ---------------- Geometry ----------------

    private static boolean clearsAll(Plan plan) {
        return clearance(plan, plan.partner, PARTNER_CLEARANCE_INCHES) >= 0
                && clearance(plan, HIVE_FRAME, HIVE_FRAME_CLEARANCE_INCHES) >= 0;
    }

    /** Prefers a plan that clears the partner, then the one with the most room to spare. */
    private static Plan better(Plan best, Plan candidate) {
        if (best == null) return candidate;
        boolean bestPartner = clearance(best, best.partner, PARTNER_CLEARANCE_INCHES) >= 0;
        boolean candidatePartner = clearance(candidate, candidate.partner, PARTNER_CLEARANCE_INCHES) >= 0;
        if (bestPartner != candidatePartner) return candidatePartner ? candidate : best;
        return room(candidate) > room(best) ? candidate : best;
    }

    private static double room(Plan plan) {
        return Math.min(clearance(plan, plan.partner, PARTNER_CLEARANCE_INCHES),
                clearance(plan, HIVE_FRAME, HIVE_FRAME_CLEARANCE_INCHES));
    }

    /**
     * Smallest separation between the robot footprint along the route and the box grown by
     * {@code margin}: negative = overlap. A null box (no partner) is infinitely far.
     */
    private static double clearance(Plan plan, double[] box, double margin) {
        if (box == null) return Double.POSITIVE_INFINITY;
        double[] grown = {box[0] - margin, box[1] - margin, box[2] + margin, box[3] + margin};
        double min = Double.POSITIVE_INFINITY;
        for (double[] p : plan.sample(COLLISION_SAMPLES)) {
            min = Math.min(min, separation(p[0], p[1], p[2], grown));
        }
        return min;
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

    /** Fraction of the total length reached at curve parameter t, from evenly spaced samples. */
    private static double completionAt(double[] length, double t) {
        double total = length[length.length - 1];
        if (total <= 1e-9) return 1;
        double index = t * (length.length - 1);
        int i = Math.min((int) Math.floor(index), length.length - 2);
        double along = length[i] + (length[i + 1] - length[i]) * (index - i);
        return along / total;
    }

    /** Curve parameter at which the length (from evenly spaced samples) reaches {@code target}. */
    private static double parameterAtLength(double[] length, double target) {
        int last = length.length - 1;
        if (length[last] <= 1e-9) return 1;
        for (int i = 1; i <= last; i++) {
            if (length[i] >= target) {
                double piece = length[i] - length[i - 1];
                double f = piece <= 1e-12 ? 0 : (target - length[i - 1]) / piece;
                return (i - 1 + f) / last;
            }
        }
        return 1;
    }

    /** Shortest signed turn from a to b, matching Pedro's linear heading interpolation. */
    public static double angleError(double a, double b) {
        double e = (b - a) % (2 * Math.PI);
        if (e > Math.PI) e -= 2 * Math.PI;
        if (e < -Math.PI) e += 2 * Math.PI;
        return e;
    }

    /**
     * Separating-axis gap between the robot rectangle (length along heading) and an axis-aligned
     * box: the largest gap over the four axes, so positive = apart (at least that far), negative = overlap.
     */
    private static double separation(double cx, double cy, double heading, double[] box) {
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
        double gap = Math.abs(dx) - (Math.abs(c) * hl + Math.abs(s) * hw + bhx);
        gap = Math.max(gap, Math.abs(dy) - (Math.abs(s) * hl + Math.abs(c) * hw + bhy));
        gap = Math.max(gap, Math.abs(dx * c + dy * s) - (hl + Math.abs(c) * bhx + Math.abs(s) * bhy));
        return Math.max(gap, Math.abs(-dx * s + dy * c) - (hw + Math.abs(s) * bhx + Math.abs(c) * bhy));
    }

    private ParkPaths() {}
}
