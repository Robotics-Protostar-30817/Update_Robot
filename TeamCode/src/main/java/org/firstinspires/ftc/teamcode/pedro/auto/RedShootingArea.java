package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.api.PoseFactory;

/** Field-coordinate shooting regions for the RED alliance. Inches. */
public final class RedShootingArea {
    private RedShootingArea() {}


    /** Classifies the robot center only; not a collision or shooting readiness check. */
    public static CellTarget selectTarget(Pose pose) {
        if (pose == null) return CellTarget.NONE;
        double x = pose.x();
        double y = pose.y();
        if (!Double.isFinite(x) || !Double.isFinite(y)
                || !Double.isFinite(pose.heading())) return CellTarget.NONE;
        // Neither alliance accepts the exact centerline.

        if (x < 0 || x > 96 || y < 0 || y > 144)
            return CellTarget.NONE;

        if (y >= 120 || (y >= 96 && x >= 24))
            return CellTarget.RED_SCORING;

        if (y <= 24 || (y <= 48 && x >= 24))
            return CellTarget.RED_AUDIENCE;

        return CellTarget.NONE;
        /*
        if (x < 0 || x >= 72 || y < 0 || y > 144) return CellTarget.NONE;

        if (y >= 120 || (y >= 96 && x >= 24)) return CellTarget.RED_SCORING;
        if (y <= 24 || (y <= 48 && x >= 24)) return CellTarget.RED_AUDIENCE;
        return CellTarget.NONE;*/
    }

    public static boolean isInShootingArea(Pose pose) {
        return selectTarget(pose) != CellTarget.NONE;
    }

    public static boolean isInUpperArea(Pose pose) {
        return selectTarget(pose) == CellTarget.RED_SCORING;
    }

    public static boolean isInLowerArea(Pose pose) {
        return selectTarget(pose) == CellTarget.RED_AUDIENCE;
    }

    /** Candidate tile centers; headings are initial suggestions, not aiming solutions. */
    /*
    public static Pose[] upperCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(12, 132, 270),
                p.of(36, 132, 270),
                p.of(60, 132, 270),
                p.of(36, 108, 270),
                p.of(60, 108, 270)
        };
    }

    public static Pose[] lowerCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(12, 12, 90),
                p.of(36, 12, 90),
                p.of(60, 12, 90),
                p.of(36, 36, 90),
                p.of(60, 36, 90)
        };
    }
*/
    /** Candidate tile centers; headings are initial suggestions, not aiming solutions. */
    public static Pose[] upperCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(12, 132, 270),
                p.of(36, 132, 270),
                p.of(60, 132, 270),
                p.of(36, 108, 270),
                p.of(60, 108, 270),
                p.of(84, 132, 270),
                p.of(84, 108, 270)
        };
    }

    public static Pose[] lowerCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(12, 12, 90),
                p.of(36, 12, 90),
                p.of(60, 12, 90),
                p.of(36, 36, 90),
                p.of(60, 36, 90),
                p.of(84, 12, 90),
                p.of(84, 36, 90)
        };
    }
}
