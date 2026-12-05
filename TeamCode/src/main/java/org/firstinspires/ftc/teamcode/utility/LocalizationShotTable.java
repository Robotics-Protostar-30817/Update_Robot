package org.firstinspires.ftc.teamcode.utility;

/** Validated stationary shots, distance from turret pivot in inches, velocity ticks/s. */
public final class LocalizationShotTable {
    private LocalizationShotTable() {}
    // Enter measured, repeatable successful velocities in ascending distance order.
    // Do not insert guessed values. Same fixed shooter geometry and PIDF as calibration.
    private static final double[][] POINTS = {
            // {distanceInches, velocityTicksPerSecond},
            {24, 900},//900
           // {26.5, 890},
            {28.5, 920}, {34,940},
            {36, 950}, {38,1000},
            {45, 1020},//V

            {50, 1050},
            {55, 1100}


    };
    public static double lookup(double distance) {
        if (!Double.isFinite(distance)) return Double.NaN;
        //for (int i=0;i<POINTS.length;i++) {
        //    double[] p=POINTS[i];
        //    if (!Double.isFinite(p[0]) || p[0]<=0 || !Double.isFinite(p[1]) || p[1]<1000 || p[1]>2500 || (i>0 && p[0]<=POINTS[i-1][0])) return Double.NaN;
        //}
        for (int i=0;i<POINTS.length;i++) {
            double[] p=POINTS[i];
            if (Math.abs(distance-p[0])<0.01) return p[1];
            if (i>0 && distance>POINTS[i-1][0] && distance<p[0]) {
                double[] a=POINTS[i-1];
                return a[1]+(p[1]-a[1])*(distance-a[0])/(p[0]-a[0]);
            }
        }
        return Double.NaN; // no extrapolation or uncalibrated fallback
    }
}
