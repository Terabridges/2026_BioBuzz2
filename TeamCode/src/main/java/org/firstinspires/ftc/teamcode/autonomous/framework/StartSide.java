package org.firstinspires.ftc.teamcode.autonomous.framework;

/** Starting end of the field as seen from the primary audience. */
public enum StartSide {
    AUDIENCE("Audience Side"), REAR("Rear Side");

    public final String label;

    StartSide(String label) { this.label = label; }

    public StartSide opposite() { return this == AUDIENCE ? REAR : AUDIENCE; }
}
