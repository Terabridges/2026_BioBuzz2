package org.firstinspires.ftc.teamcode.autonomous.framework;

/**
 * Where along our Loading Zone the robot parks, named from the audience view:
 * BOTTOM is the end nearest the audience wall, TOP the end nearest the rear wall.
 * The same names mean the same field direction for both alliances.
 */
public enum ParkSpot {
    BOTTOM("Bottom (audience end)"),
    MIDDLE("Middle"),
    TOP("Top (rear end)");

    public final String label;

    ParkSpot(String label) {
        this.label = label;
    }

    public ParkSpot next() {
        ParkSpot[] spots = values();
        return spots[(ordinal() + 1) % spots.length];
    }
}
