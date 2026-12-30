package org.firstinspires.ftc.teamcode.utility.visionUtility;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.List;

public class DetectedBall {
    public enum BallType { POLLEN, RED, BLUE }

    public enum ProjectionMode {
        /** Your 31.95-inch offset matrix (accurate near ~20 in center; horizon leveled by default). */
        NEW_HOMOGRAPHY,
        /** Your previous matrix plus its empirical forward linear correction. */
        OLD_HOMOGRAPHY_CORRECTED,
        /** Exact 3D ray-plane intersection using physical camera mount measurements. */
        CAMERA_TRIG
    }

    // --- ACTIVE MODE & STREAM CONFIG ---
    private static final ProjectionMode PROJECTION_MODE = ProjectionMode.NEW_HOMOGRAPHY;
    private static final double IMAGE_WIDTH = 640.0;
    private static final double IMAGE_HEIGHT = 480.0;
    private static final double IMAGE_CENTER_X = IMAGE_WIDTH / 2.0;

    // --- FIELD & BALL CONSTANTS (match BALL_RADIUS_INCHES in TrackingControl.java!) ---
    public static final double FIELD_SIZE_INCHES = 144.0;
    public static final double BALL_RADIUS_INCHES = 1.5;
    private static final double WALL_SNAP_MARGIN_INCHES = 12.0;
    private static final double MIN_VALID_FORWARD_INCHES = 0.0;
    private static final double MAX_VALID_FORWARD_INCHES = 130.0;

    // --- SHARED LATERAL TRIM (+ = camera mounted left of robot center) ---
    private static final double CAMERA_LEFT_OFFSET_INCHES = 0.0;

    // --- NEW MATRIX TUNING ---
    // Evaluates denominator z at IMAGE_CENTER_X so u=320 is unchanged while killing L-R tilt.
    // Set to false only if your camera actually has a physical ~1.9 deg roll.
    private static final boolean LEVEL_NEW_HORIZON = true;
    // Optional linear fit if far-field balls (>30 in) read long/short (1.0 / 0.0 = untouched)
    private static final double NEW_DEPTH_SCALE = 1.0;
    private static final double NEW_DEPTH_OFFSET_INCHES = 0.0;

    private static final double[][] NEW_HOMOGRAPHY_MATRIX = {
            { 0.242475, -0.006544, -71.117437 },
            { 0.005748,  0.047899, 164.556732 },
            { 0.000945,  0.028829,   1.000000 }
    };

    // --- OLD MATRIX + CORRECTION (ready as a 1-line fallback via PROJECTION_MODE) ---
    private static final double OLD_ROBOT_CENTER_TO_TILE_EDGE_INCHES = 19.0 + 7.5;
    private static final double OLD_INCHES_PER_MAP_PIXEL = 24.0 / 240.0;

    private static final double[][] OLD_HOMOGRAPHY_MATRIX = {
            {  2.01482,  7.69742, -293.55018 },
            {  0.09036, 14.80678, -745.35037 },
            { -0.00005,  0.02510,    1.00000 }
    };

    // --- 3D CAMERA TRIG SETTINGS (measure/check in Limelight UI before selecting CAMERA_TRIG) ---
    private static final double CAMERA_HEIGHT_INCHES = 5;          // Lens center height off floor
    private static final double CAMERA_FORWARD_OFFSET_INCHES = 7.2;   // + = ahead of robot center
    private static final double CAMERA_MOUNT_PITCH_DOWN_DEG = 25.0;   // Positive = tilted downward
    private static final double CAMERA_HFOV_DEG = 62.0;               // Verify in Limelight UI
    private static final double CAMERA_VFOV_DEG = 49.0;               // Verify in Limelight UI
    // 0.0 because cameraY uses bottom-most bounding-box pixel touching the floor.
    // If you switch cameraY to target center pixel, use BALL_RADIUS_INCHES instead.
    private static final double TRIG_TARGET_HEIGHT_INCHES = 0.0;

    // --- TRACKER & FILTER CONSTANTS ---
    private static final double MAX_VALID_SPEED_IPS = 20.0;
    private static final double VELOCITY_DEADBAND_IPS = 1.5;
    private static final double POSITION_SMOOTH_ALPHA = 0.65;         // 0.65 new + 0.35 old
    private static final double POSITION_SMOOTH_MAX_JUMP_INCHES = 2.5;

    // --- INSTANCE DATA ---
    private final BallType type;
    private final double id;
    private final double area;
    private final double cameraX;
    private final double cameraY;
    private final double robotForwardX;
    private final double robotLeftY;
    private final double rawGlobalX;
    private final double rawGlobalY;

    private volatile double confidence;
    private volatile double globalX;
    private volatile double globalY;

    public volatile double vx = 0.0;
    public volatile double vy = 0.0;
    public volatile long lastUpdateTime = System.currentTimeMillis();

    public DetectedBall(LLResultTypes.DetectorResult result, Pose robotPose) {
        if (result == null || robotPose == null
                || !Double.isFinite(robotPose.x())
                || !Double.isFinite(robotPose.y())
                || !Double.isFinite(robotPose.heading())) {
            this.type = BallType.POLLEN;
            this.id = -1.0;
            this.area = 0.0;
            this.confidence = 0.0;
            this.cameraX = Double.NaN;
            this.cameraY = Double.NaN;
            this.robotForwardX = Double.NaN;
            this.robotLeftY = Double.NaN;
            this.rawGlobalX = Double.NaN;
            this.rawGlobalY = Double.NaN;
            this.globalX = Double.NaN;
            this.globalY = Double.NaN;
            return;
        }

        this.type = parseType(result.getClassName());
        this.id = result.getClassId();
        double rawArea = result.getTargetArea();
        this.area = Double.isFinite(rawArea) ? rawArea : 0.0;
        double rawConf = result.getConfidence();
        this.confidence = Double.isFinite(rawConf) ? rawConf : 0.0;

        // 1. Pull center X and bottom-most valid corner Y with null/finite guards
        double rawCamX = result.getTargetXPixels();
        double bottomY = result.getTargetYPixels();
        List<List<Double>> corners = result.getTargetCorners();
        if (corners != null && !corners.isEmpty()) {
            double maxY = Double.NEGATIVE_INFINITY;
            for (List<Double> corner : corners) {
                if (corner != null && corner.size() >= 2
                        && corner.get(0) != null && corner.get(1) != null
                        && Double.isFinite(corner.get(0)) && Double.isFinite(corner.get(1))) {
                    if (corner.get(1) > maxY) {
                        maxY = corner.get(1);
                    }
                }
            }
            if (Double.isFinite(maxY)) {
                bottomY = maxY;
            }
        }
        this.cameraX = rawCamX;
        this.cameraY = bottomY;

        if (!Double.isFinite(this.cameraX) || !Double.isFinite(this.cameraY)) {
            this.robotForwardX = Double.NaN;
            this.robotLeftY = Double.NaN;
            this.rawGlobalX = Double.NaN;
            this.rawGlobalY = Double.NaN;
            this.globalX = Double.NaN;
            this.globalY = Double.NaN;
            return;
        }

        // 2. Project image pixel to PedroPathing robot-centric inches (+X = forward, +Y = left)
        double[] robotCentric = projectToRobotCentric(this.cameraX, this.cameraY);
        this.robotForwardX = robotCentric[0];
        this.robotLeftY = robotCentric[1];

        if (!Double.isFinite(this.robotForwardX) || !Double.isFinite(this.robotLeftY)
                || this.robotForwardX < MIN_VALID_FORWARD_INCHES
                || this.robotForwardX > MAX_VALID_FORWARD_INCHES) {
            this.rawGlobalX = Double.NaN;
            this.rawGlobalY = Double.NaN;
            this.globalX = Double.NaN;
            this.globalY = Double.NaN;
            return;
        }

        // 3. Rotate by robot heading and translate to global field coordinates
        double heading = robotPose.heading();
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        this.rawGlobalX = robotPose.x() + (this.robotForwardX * cosH - this.robotLeftY * sinH);
        this.rawGlobalY = robotPose.y() + (this.robotForwardX * sinH + this.robotLeftY * cosH);

        // 4. Snap small wall/reflection overshoots to the wall; reject wildly invalid points
        boolean withinSnapBounds = Double.isFinite(this.rawGlobalX) && Double.isFinite(this.rawGlobalY)
                && this.rawGlobalX >= -WALL_SNAP_MARGIN_INCHES
                && this.rawGlobalX <= FIELD_SIZE_INCHES + WALL_SNAP_MARGIN_INCHES
                && this.rawGlobalY >= -WALL_SNAP_MARGIN_INCHES
                && this.rawGlobalY <= FIELD_SIZE_INCHES + WALL_SNAP_MARGIN_INCHES;

        if (withinSnapBounds) {
            this.globalX = clampToField(this.rawGlobalX);
            this.globalY = clampToField(this.rawGlobalY);
        } else {
            this.globalX = Double.NaN;
            this.globalY = Double.NaN;
        }
    }

    private static double[] projectToRobotCentric(double pixelX, double pixelY) {
        switch (PROJECTION_MODE) {
            case OLD_HOMOGRAPHY_CORRECTED: {
                double[] mapPixels = applyHomography(OLD_HOMOGRAPHY_MATRIX, pixelX, pixelY, pixelX);
                if (!Double.isFinite(mapPixels[0]) || !Double.isFinite(mapPixels[1])) {
                    return new double[]{ Double.NaN, Double.NaN };
                }
                double forwardFromTileEdge = (290.0 - mapPixels[1]) * OLD_INCHES_PER_MAP_PIXEL;
                double leftFromTileCenter = (320.0 - mapPixels[0]) * OLD_INCHES_PER_MAP_PIXEL;
                double rawForwardX = forwardFromTileEdge + OLD_ROBOT_CENTER_TO_TILE_EDGE_INCHES;
                double forwardX = (rawForwardX + 17.56638) / 1.45456;
                double leftY = leftFromTileCenter + CAMERA_LEFT_OFFSET_INCHES;
                return new double[]{ forwardX, leftY };
            }

            case CAMERA_TRIG: {
                double nx = (pixelX - IMAGE_WIDTH / 2.0) / (IMAGE_WIDTH / 2.0);
                double ny = (IMAGE_HEIGHT / 2.0 - pixelY) / (IMAGE_HEIGHT / 2.0);

                // Camera frame: +X optical axis forward, +Y left, +Z up
                double rayCamX = 1.0;
                double rayCamY = -nx * Math.tan(Math.toRadians(CAMERA_HFOV_DEG / 2.0));
                double rayCamZ =  ny * Math.tan(Math.toRadians(CAMERA_VFOV_DEG / 2.0));

                double pitchRad = Math.toRadians(CAMERA_MOUNT_PITCH_DOWN_DEG);
                double cosP = Math.cos(pitchRad);
                double sinP = Math.sin(pitchRad);

                double rayForward = rayCamX * cosP + rayCamZ * sinP;
                double rayLeft = rayCamY;
                double rayUp = -rayCamX * sinP + rayCamZ * cosP;

                // Reject rays parallel to or above the target plane
                if (rayUp >= -1e-4) {
                    return new double[]{ Double.NaN, Double.NaN };
                }
                double t = (TRIG_TARGET_HEIGHT_INCHES - CAMERA_HEIGHT_INCHES) / rayUp;
                if (!Double.isFinite(t) || t <= 0.0) {
                    return new double[]{ Double.NaN, Double.NaN };
                }

                double forwardX = CAMERA_FORWARD_OFFSET_INCHES + (t * rayForward);
                double leftY = CAMERA_LEFT_OFFSET_INCHES + (t * rayLeft);
                return new double[]{ forwardX, leftY };
            }

            case NEW_HOMOGRAPHY:
            default: {
                double zPixelX = LEVEL_NEW_HORIZON ? IMAGE_CENTER_X : pixelX;
                double[] matrixInches = applyHomography(NEW_HOMOGRAPHY_MATRIX, pixelX, pixelY, zPixelX);
                if (!Double.isFinite(matrixInches[0]) || !Double.isFinite(matrixInches[1])) {
                    return new double[]{ Double.NaN, Double.NaN };
                }
                // matrixInches[1] maps positive to forward; matrixInches[0] maps positive to right
                double forwardX = matrixInches[1] * NEW_DEPTH_SCALE + NEW_DEPTH_OFFSET_INCHES;
                double leftY = -matrixInches[0] + CAMERA_LEFT_OFFSET_INCHES;
                return new double[]{ forwardX, leftY };
            }
        }
    }

    private static double[] applyHomography(double[][] m, double numPixelX, double pixelY, double zPixelX) {
        double z = m[2][0] * zPixelX + m[2][1] * pixelY + m[2][2];
        // Reject zero or negative denominators (points at or above the calibrated horizon)
        if (!Double.isFinite(z) || z <= 1e-6) {
            return new double[]{ Double.NaN, Double.NaN };
        }
        double x = (m[0][0] * numPixelX + m[0][1] * pixelY + m[0][2]) / z;
        double y = (m[1][0] * numPixelX + m[1][1] * pixelY + m[1][2]) / z;
        return new double[]{ x, y };
    }

    public void updatePositionAndVelocity(double newX, double newY, double rawVx, double rawVy) {
        // Do NOT refresh lastUpdateTime on invalid coordinates (prevents ghost balls)
        if (!Double.isFinite(newX) || !Double.isFinite(newY)) {
            return;
        }
        if (newX < -WALL_SNAP_MARGIN_INCHES || newX > FIELD_SIZE_INCHES + WALL_SNAP_MARGIN_INCHES
                || newY < -WALL_SNAP_MARGIN_INCHES || newY > FIELD_SIZE_INCHES + WALL_SNAP_MARGIN_INCHES) {
            return;
        }

        double clampedX = clampToField(newX);
        double clampedY = clampToField(newY);

        if (Double.isFinite(rawVx) && Double.isFinite(rawVy)
                && Math.hypot(rawVx, rawVy) <= MAX_VALID_SPEED_IPS) {
            this.vx = (this.vx * 0.7) + (rawVx * 0.3);
            this.vy = (this.vy * 0.7) + (rawVy * 0.3);
            if (Math.hypot(this.vx, this.vy) < VELOCITY_DEADBAND_IPS) {
                this.vx = 0.0;
                this.vy = 0.0;
            }
        } else {
            this.vx = 0.0;
            this.vy = 0.0;
        }

        // Gently smooth tiny camera jitter on stationary balls; snap immediately on real motion
        if (Double.isFinite(this.globalX) && Double.isFinite(this.globalY)
                && Math.hypot(clampedX - this.globalX, clampedY - this.globalY) <= POSITION_SMOOTH_MAX_JUMP_INCHES) {
            this.globalX = this.globalX + POSITION_SMOOTH_ALPHA * (clampedX - this.globalX);
            this.globalY = this.globalY + POSITION_SMOOTH_ALPHA * (clampedY - this.globalY);
        } else {
            this.globalX = clampedX;
            this.globalY = clampedY;
        }

        this.lastUpdateTime = System.currentTimeMillis();
    }

    private static double clampToField(double value) {
        return Math.max(BALL_RADIUS_INCHES, Math.min(FIELD_SIZE_INCHES - BALL_RADIUS_INCHES, value));
    }

    private static BallType parseType(String name) {
        if (name == null) return BallType.POLLEN;
        String lower = name.toLowerCase();
        if (lower.contains("red")) return BallType.RED;
        if (lower.contains("blue")) return BallType.BLUE;
        return BallType.POLLEN;
    }

    public BallType getType() { return type; }
    public double getId() { return id; }
    public double getArea() { return area; }
    public double getGlobalX() { return globalX; }
    public double getGlobalY() { return globalY; }
    public double getRawGlobalX() { return rawGlobalX; }
    public double getRawGlobalY() { return rawGlobalY; }
    public double getRobotForwardX() { return robotForwardX; }
    public double getRobotLeftY() { return robotLeftY; }
    public double getConfidence() { return confidence; }
    public void setConfidence(double confidence) {
        if (Double.isFinite(confidence)) {
            this.confidence = confidence;
        }
    }
    public double getCameraX() { return cameraX; }
    public double getCameraY() { return cameraY; }
    public boolean isValid() { return Double.isFinite(globalX) && Double.isFinite(globalY); }
    public Pose toPose() { return new Pose(globalX, globalY, 0.0); }
}