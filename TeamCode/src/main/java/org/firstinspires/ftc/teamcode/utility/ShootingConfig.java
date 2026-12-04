package org.firstinspires.ftc.teamcode.utility;

public final class ShootingConfig {

    //save shooting parameters for each shooting position
    public static class ShootingProfile {

        public final double targetVelocity;
        public final double stableSeconds;
        public final double feedPower;
        //public final double feedDurationSeconds;
        public final double timeoutSeconds;

       // private final double Shooting_Max_Timeout=6;
        public ShootingProfile(
                double targetVelocity,
                double stableSeconds,
                double feedPower,
                double timeoutSeconds) {

            this.targetVelocity = targetVelocity;
            this.stableSeconds = stableSeconds;
            this.feedPower = feedPower;
           // this.feedDurationSeconds = feedDurationSeconds;
            this.timeoutSeconds = timeoutSeconds;
        }
    }

    private ShootingConfig() {}

     // General shooting parameters
    public static final double FEED_POWER = 1.0;
    private static final double Shooting_Max_Timeout=5;
    private static final double Long_Shooting_Max_Timeout=8;
    private static final double Short_Shooting_Max_Timeout =4;//?
    public static final double VELOCITY_TOLERANCE = 50;
    public static final double INITIAL_STABLE_SECONDS = 2.0;

    public static final double MAX_SHOT_SECONDS = 6.0;

    // Default shooting parameters
    public static final double DEFAULT_VELOCITY = 1100;

    public static final double DEFAULT_FEED_SECONDS = 1.6;

    // Scoring-side shooting
    //public static final double SCORING_VELOCITY = 1300;

    public static final double SCORING_FEED_SECONDS = 1.6;

    // Audience-side shooting
    //public static final double AUDIENCE_VELOCITY = 1300;

    public static final double AUDIENCE_FEED_SECONDS = 1.6;

    public static final ShootingProfile Long_autoShooting =
            new ShootingProfile(1100, 0.5, 1.0, Long_Shooting_Max_Timeout);

    public static final ShootingProfile close_autoShooting =
            new ShootingProfile(900, 0.5, 1.0, Short_Shooting_Max_Timeout);
    public static final ShootingProfile autoShooting =
            new ShootingProfile(1100,0.5, 1.0, Shooting_Max_Timeout);
    public static final ShootingProfile autoShooting_low =
            new ShootingProfile(1000,0.5,1.0, Shooting_Max_Timeout);

    public static final ShootingProfile autoShooting_1075 =
            new ShootingProfile(1075, 0.5, 1.0, Shooting_Max_Timeout);
    // General shooting parameters
}