package org.firstinspires.ftc.teamcode.utility;

/** Empirical calibration for stationary shooting at a fixed target height.
 * Distance is horizontal, from the shooter exit to the target center.
 * Velocity is motor encoder ticks/sec; angle is degrees above horizontal.
 */
public final class ShootingCalibration {
    private ShootingCalibration() {}

    public static final class CalibrationPoint {
        public final double distanceInches;
        public final double targetVelocity;
        public final double launchAngleDegrees;

        public CalibrationPoint(double distanceInches, double targetVelocity,
                                double launchAngleDegrees) {
            if (!Double.isFinite(distanceInches) || distanceInches <= 0
                    || !Double.isFinite(targetVelocity) || targetVelocity <= 0
                    || (!Double.isNaN(launchAngleDegrees)
                    && (!Double.isFinite(launchAngleDegrees)
                    || launchAngleDegrees < 0 || launchAngleDegrees > 90))) {
                throw new IllegalArgumentException("Invalid calibration point");
            }
            this.distanceInches = distanceInches;
            this.targetVelocity = targetVelocity;
            this.launchAngleDegrees = launchAngleDegrees;
        }

        public boolean hasLaunchAngle() {
            return Double.isFinite(launchAngleDegrees);
        }
    }

    // Insert measured, successful calibration points in ascending distance order.
    // Use Double.NaN for an uncalibrated launch angle.
    // Do not mix different fixed hood settings or target heights in this table.
    private static final CalibrationPoint[] POINTS = {
            // new CalibrationPoint(measuredDistance, measuredVelocity, Double.NaN),
    };

    static {
        for (int i = 1; i < POINTS.length; i++) {
            if (POINTS[i].distanceInches <= POINTS[i - 1].distanceInches) {
                throw new IllegalStateException("Calibration distances must be strictly increasing");
            }
        }
    }

    public static CalibrationPoint[] getPoints() {
        return POINTS.clone();
    }

    public static boolean isCalibrated(double distanceInches) {
        return Double.isFinite(distanceInches) && POINTS.length > 0
                && distanceInches >= POINTS[0].distanceInches
                && distanceInches <= POINTS[POINTS.length - 1].distanceInches;
    }

    /** Returns null outside the calibrated range. Never extrapolates. */
    public static CalibrationPoint lookup(double distanceInches) {
        if (!isCalibrated(distanceInches)) return null;
        for (int i = 0; i < POINTS.length; i++) {
            CalibrationPoint upper = POINTS[i];
            if (distanceInches == upper.distanceInches) return upper;
            if (distanceInches < upper.distanceInches) {
                CalibrationPoint lower = POINTS[i - 1];
                double t = (distanceInches - lower.distanceInches)
                        / (upper.distanceInches - lower.distanceInches);
                double velocity = interpolate(lower.targetVelocity, upper.targetVelocity, t);
                double angle = lower.hasLaunchAngle() && upper.hasLaunchAngle()
                        ? interpolate(lower.launchAngleDegrees, upper.launchAngleDegrees, t)
                        : Double.NaN;
                return new CalibrationPoint(distanceInches, velocity, angle);
            }
        }
        return null;
    }

    private static double interpolate(double a, double b, double t) {
        return a + (b - a) * t;
    }
}
