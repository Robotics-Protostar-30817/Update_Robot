package org.firstinspires.ftc.teamcode.utility;

public final class FlywheelConfig {

    private FlywheelConfig() {}

    // Encoder and transmission
    public static final double TICKS_PER_REV = 28.0;
    public static final double BELT_RATIO = 1.0;
    //public static final double RATED_MOTOR_RPM = 6000.0;

    // PIDF coefficients
    public static final double kP = 10.0;
    public static final double kI = 3.0;
    public static final double kD = 0.0;
    public static final double kF = 11.7;

    // Velocity control
    public static final double VELOCITY_TOLERANCE = 50.0;

    public static final double IDLE_VELOCITY = 800;
}
