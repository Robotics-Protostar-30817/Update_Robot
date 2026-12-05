package org.firstinspires.ftc.teamcode.pedro.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;


/**
 * Navigation waypoints for the Blue Audience autonomous.
 *
 * <p>IMPORTANT: The strategy image has no coordinate/heading labels. The poses
 * below are estimates from the 144-inch field grid, not measured instructions.
 * Verify them against the field and robot orientation BEFORE enabling motion.
 * The diagonal parking segment has not been collision-clearance certified.
 */
public final class BlueAudiencePaths {
    private final PoseFactory p = PoseFactory.degrees();
    //public final Pose blue_corner = p.of(136, 9.5,270);

    //public final Pose red_corner =p.of(14,136, 270);
    //public final Pose parkOnlyPos = p.of(129, 24,270);
    //public final static Pose
    // Estimated image positions: left green point, green/purple junction,
    // upper green point, and upper-left purple point respectively.
    public final Pose startPose = p.of(85.0, 8.0, 90.0);
    public final Pose scoringPose = p.of(85.0, 17.0, 90.0);
    public final Pose turningPose90 = p.of(96,20, 90);
    public final Pose turningPose270 = p.of(96, 20, 270);
    public final Pose flowerPose = p.of(96.0, 15.0, 270.0);
    public final Pose parkPose = p.of(132.0, 24.0, 90.0);


    public final Path parkOnly;

    public final Path initialApproach;//from start to scoring
    public final Path driveToTurningPoint; //from scoring to turning point
    public final Path driveToFlower;  //from turning point to flower
    public final Path flowerToTurningPoint; //back from flower
    //public final Path flowerToScoring;
    public final Path turningPointToScoring; //back to scoring
    public final Path scoringToPark;

    /** Constructs the four estimated strategy segments. */
    public BlueAudiencePaths() {

        parkOnly = straight(scoringPose,parkPose);

        initialApproach = straight(startPose, scoringPose);

        //flowerToScoring = fixHeadingStraight(flowerPose, scoringPose);
        scoringToPark = fixHeadingStraight(scoringPose, parkPose);


        driveToTurningPoint =
                straight(scoringPose, turningPose90);

        driveToFlower =
                straight(turningPose270, flowerPose);

        flowerToTurningPoint =
                straight(flowerPose, turningPose270);

        turningPointToScoring =
                straight(turningPose90, scoringPose);
        //driveToFlower = fixHeadingStraight(scoringPose, collectionPose);
        //flowerToScoring = fixHeadingStraight(flowerPose, scoringPose);
    }

    /**
     * Constructs a line with heading interpolation.
     * @param from start pose
     * @param to destination pose
     * @return Pedro path
     */
    private static Path straight(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    /**
     * Builds a direct emergency route from the current measured pose.
     * IMPORTANT: Check obstacles and clearance before running this route.
     * @param currentPose current measured robot pose
     * @return emergency route
     */
    public Path emergencyPark(Pose currentPose) {
        return straight(currentPose, parkPose);
    }

    // public Path emergencyPark(Pose currentPose){
    //     if (currentPose.x()<30 && currentPose.y()>30){
    //         return straight(currentPose,parkPose);
    //     }
    //     return curve(currentPose,controlLegPose,parkPose);
    // }
    public static Path fixHeadingStraight(Pose from, Pose to){
        return Paths.line(from,to).constant(to.heading());
    }

    /**
     * Constructs a replacement path for an interrupted task (recovery path)
     * @param taskName  navigation task name
     * @param currentPose current robot pose
     * @param targetPose expected destination
     *
     * @return replacement path, or null if no safe route exists
     */
    public Path recoverPath(String taskName, Pose currentPose, Pose targetPose){
        switch(taskName){
            case "Initial Approach Path":
                return fixHeadingStraight(currentPose,scoringPose);
            case "Drive to Flower":
                return fixHeadingStraight(currentPose,flowerPose);
            case "Flower to Scoring":
                return fixHeadingStraight(currentPose,scoringPose);
            case "Drive to Park":
                return fixHeadingStraight(currentPose,parkPose);
            case "Emergency Park":
                return fixHeadingStraight(currentPose,parkPose);
            default:
                return null;

        }
    }
}

