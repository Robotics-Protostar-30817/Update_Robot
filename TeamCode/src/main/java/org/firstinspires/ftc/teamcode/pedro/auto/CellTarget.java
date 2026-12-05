package org.firstinspires.ftc.teamcode.pedro.auto;
/** Measured field coordinates in inches; facing is outward from the cell. */
public enum CellTarget {
    RED_AUDIENCE(59, 59, 59, -1),
    RED_SCORING(59, 85, 59, 1),

    BLUE_AUDIENCE(85, 59, 59, -1),
    BLUE_SCORING (85, 85, 59,  1),
   // BLUE_AUDIENCE(85, 85, 59, -1),
   // BLUE_SCORING(85, 59, 59, 1),
    NONE(Double.NaN, Double.NaN, Double.NaN, 0);

    public final double x, y, z;
    public final int facingY;
    CellTarget(double x, double y, double z, int facingY) {
        this.x=x; this.y=y; this.z=z; this.facingY=facingY;
    }
}