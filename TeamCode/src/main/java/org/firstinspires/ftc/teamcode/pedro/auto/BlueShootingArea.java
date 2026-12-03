package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.api.PoseFactory;

/** Field-coordinate shooting regions for the BLUE alliance. Inches. */
public final class BlueShootingArea {
    private BlueShootingArea() {}


    /** Classifies the robot center only; not a collision or shooting readiness check. */
    public static CellTarget selectTarget(Pose pose) {
        if (pose == null) return CellTarget.NONE;
        double x = pose.x();
        double y = pose.y();
        if (!Double.isFinite(x) || !Double.isFinite(y)
                || !Double.isFinite(pose.heading())) return CellTarget.NONE;
        // Neither alliance accepts the exact centerline.

        if (x < 48 || x > 144 || y < 0 || y > 144)
            return CellTarget.NONE;

        if (y >= 120 || (y >= 96 && x <= 120))
            return CellTarget.BLUE_SCORING;

        if (y <= 24 || (y <= 48 && x <= 120))
            return CellTarget.BLUE_AUDIENCE;

        return CellTarget.NONE;
        /*
        if (x <= 72 || x > 144 || y < 0 || y > 144) return CellTarget.NONE;

        if (y >= 120 || (y >= 96 && x <= 120)) return CellTarget.BLUE_SCORING;
        if (y <= 24 || (y <= 48 && x <= 120)) return CellTarget.BLUE_AUDIENCE;
        return CellTarget.NONE;*/
    }

    public static boolean isInShootingArea(Pose pose) {
        return selectTarget(pose) != CellTarget.NONE;
    }

    public static boolean isInUpperArea(Pose pose) {
        return selectTarget(pose) == CellTarget.BLUE_AUDIENCE;
    }

    public static boolean isInLowerArea(Pose pose) {
        return selectTarget(pose) == CellTarget.BLUE_SCORING;
    }

    /** Candidate tile centers; headings are initial suggestions, not aiming solutions. */
    /*
    public static Pose[] upperCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(132, 132, 270),
                p.of(108, 132, 270),
                p.of(84, 132, 270),
                p.of(108, 108, 270),
                p.of(84, 108, 270)
        };
    }

    public static Pose[] lowerCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(132, 12, 90),
                p.of(108, 12, 90),
                p.of(84, 12, 90),
                p.of(108, 36, 90),
                p.of(84, 36, 90)
        };
    }
*/
    /** Candidate tile centers; headings are initial suggestions, not aiming solutions. */
    public static Pose[] upperCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(132, 132, 270),
                p.of(108, 132, 270),
                p.of(84, 132, 270),
                p.of(108, 108, 270),
                p.of(84, 108, 270),
                p.of(60, 132, 270),
                p.of(60, 108, 270)
        };
    }

    public static Pose[] lowerCalibrationPoses() {
        PoseFactory p = PoseFactory.degrees();
        return new Pose[] {
                p.of(132, 12, 90),
                p.of(108, 12, 90),
                p.of(84, 12, 90),
                p.of(108, 36, 90),
                p.of(84, 36, 90),
                p.of(60, 12, 90),
                p.of(60, 36, 90)
        };
    }
}
