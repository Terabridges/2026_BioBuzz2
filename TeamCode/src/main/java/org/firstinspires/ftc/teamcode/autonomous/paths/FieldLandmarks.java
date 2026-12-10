package org.firstinspires.ftc.teamcode.autonomous.paths;

import com.pedropathing.math.Pose;

/**
 * BIOBUZZ field dimensions and landmark coordinates in inches.
 * From the audience view, the origin is the near-left inside corner, +X points
 * right, and +Y points toward the rear of the field.
 *
 * The 141.5-inch planning frame matches the Pedro Pathing Visualizer.
 * Positions are derived from nominal field dimensions, tile locations, and CAD.
 * Landmark headings are zero placeholders. Use robot-center placements from
 * {@link FieldPoses} when building paths.
 *
 * Derivations and official sources are in TeamCode/doc/field-poses.md.
 */
public final class FieldLandmarks {
    public static final double FIELD_SIZE_INCHES = 141.5;
    public static final double FIELD_CENTER_INCHES = FIELD_SIZE_INCHES / 2.0;
    public static final double TILE_SIZE_INCHES = 24.0;

    public static final double LOADING_ZONE_WIDTH_INCHES = 23.0;
    public static final double LOADING_ZONE_DEPTH_INCHES = 11.0;
    public static final double GARDEN_WIDTH_INCHES = 23.0;
    public static final double GARDEN_DEPTH_INCHES = 2.0;
    public static final double HIVE_FRAME_WIDTH_INCHES = 49.46;
    public static final double HIVE_FRAME_DEPTH_INCHES = 38.95;

    /** Coordinate of an interior tile seam (1–5) counted from the origin-side wall. */
    public static double tileSeam(int seam) {
        return FIELD_CENTER_INCHES + (seam - 3) * TILE_SIZE_INCHES;
    }

    /** Center of the fixed HIVE frame. */
    public static final Pose HIVE_FRAME_CENTER =
            new Pose(FIELD_CENTER_INCHES, FIELD_CENTER_INCHES);

    /** Height of the midpoint of the raised opening above the tiles. */
    public static final double HIVE_CELL_UP_AIM_HEIGHT_INCHES = 59.47;

    // Front-rib opening midpoints from official CAD v26-27.2, with nominal left/right symmetry.
    // Only one CELL per alliance is raised at a time.
    private static final double HIVE_SIDE_OFFSET_INCHES = 12.75;
    private static final double RAISED_CELL_END_OFFSET_INCHES = 15.82;
    public static final Pose RED_HIVE_AUDIENCE_CELL_UP_AIM =
            new Pose(FIELD_CENTER_INCHES - HIVE_SIDE_OFFSET_INCHES,
                    FIELD_CENTER_INCHES - RAISED_CELL_END_OFFSET_INCHES);
    public static final Pose RED_HIVE_REAR_CELL_UP_AIM =
            new Pose(RED_HIVE_AUDIENCE_CELL_UP_AIM.x(), FIELD_CENTER_INCHES + RAISED_CELL_END_OFFSET_INCHES);
    public static final Pose BLUE_HIVE_AUDIENCE_CELL_UP_AIM =
            new Pose(FIELD_CENTER_INCHES + HIVE_SIDE_OFFSET_INCHES, RED_HIVE_AUDIENCE_CELL_UP_AIM.y());
    public static final Pose BLUE_HIVE_REAR_CELL_UP_AIM =
            new Pose(BLUE_HIVE_AUDIENCE_CELL_UP_AIM.x(), RED_HIVE_REAR_CELL_UP_AIM.y());

    // Gardens at A1 (red) and F6 (blue), measured to the centers of the taped strips.
    public static final Pose RED_GARDEN_CENTER =
            new Pose(GARDEN_WIDTH_INCHES / 2.0, GARDEN_DEPTH_INCHES / 2.0);
    public static final Pose BLUE_GARDEN_CENTER =
            new Pose(FIELD_SIZE_INCHES - RED_GARDEN_CENTER.x(), FIELD_SIZE_INCHES - RED_GARDEN_CENTER.y());

    // Loading Zones at A5 (red) and F2 (blue). Width runs along the side wall.
    public static final Pose RED_LOADING_ZONE_CENTER =
            new Pose(LOADING_ZONE_DEPTH_INCHES / 2.0, (tileSeam(4) + tileSeam(5)) / 2.0);
    public static final Pose BLUE_LOADING_ZONE_CENTER =
            new Pose(FIELD_SIZE_INCHES - RED_LOADING_ZONE_CENTER.x(),
                    FIELD_SIZE_INCHES - RED_LOADING_ZONE_CENTER.y());

    // Flower wall attachment points at the B/C and D/E seams.
    public static final Pose FLOWER_AUDIENCE_RIGHT_WALL_ANCHOR =
            new Pose(tileSeam(4), 0.0);
    public static final Pose FLOWER_REAR_LEFT_WALL_ANCHOR =
            new Pose(tileSeam(2), FIELD_SIZE_INCHES);
    public static final Pose FLOWER_PARK_LEFT_WALL_ANCHOR =
            new Pose(0.0, tileSeam(2));
    public static final Pose FLOWER_BLUE_RIGHT_WALL_ANCHOR =
            new Pose(FIELD_SIZE_INCHES, tileSeam(4));

    private FieldLandmarks() {}
}
