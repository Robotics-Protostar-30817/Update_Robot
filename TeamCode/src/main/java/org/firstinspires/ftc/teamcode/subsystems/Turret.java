package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.InstantCommand;

/** Encoder-relative position hold. Align turret forward before INIT. */
public final class Turret implements Subsystem {
    public static final Turret INSTANCE = new Turret();
    public static final double TICKS_PER_MOTOR_REV = 384.5;
    public static double MOTOR_REVS_PER_TURRET_REV = 124/20.0;
    public static double MIN_ANGLE_DEG = -120.0;
    public static double MAX_ANGLE_DEG = 120.0;
    public static double MAX_POWER = 0.8;
    public static double ANGLE_TOLERANCE_DEG = 1.5;
    private DcMotorEx motor;
    private int zeroTicks;
    private double targetAngleDeg;
    private boolean holding;
    private Turret() {}

    /*
    public void init(DcMotorEx turretMotor) {
        motor = turretMotor;
        //holdForward();
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setTargetPosition(0);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        //holdForward();
        zeroTicks = motor.getCurrentPosition();
        //holdForward();
    }*/

    public void init(DcMotorEx turretMotor) {
            motor = turretMotor;

            // Disable any previous powered movement.
            motor.setPower(0.0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // Configure hardware.
            motor.setDirection(DcMotorSimple.Direction.FORWARD);
            motor.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE);

            // Establish relative encoder zero.
            zeroTicks = motor.getCurrentPosition();

            // Clear previous position target.
            motor.setTargetPosition(zeroTicks);

            targetAngleDeg = 0.0;
            holding = false;

            motor.setPower(0.0);

    }

    public void disableRotation() {
        holding = false;

        if (motor != null) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void holdForward() { setTargetAngle(0.0); }

    /*
    public void setTargetAngle(double degrees) {
        if (motor == null) throw new IllegalStateException("Turret not initialized");
        if (!Double.isFinite(degrees)) throw new IllegalArgumentException("Invalid angle");
        targetAngleDeg = Range.clip(degrees, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        motor.setTargetPosition(zeroTicks + (int) Math.round(targetAngleDeg * getTicksPerTurretDegree()));
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(MAX_POWER);
        holding = true;
    }*/

    public void setTargetAngle(double degrees) {
        if (motor == null) throw new IllegalStateException("Turret not initialized");
        if (!Double.isFinite(degrees)) throw new IllegalArgumentException("Invalid angle");
        targetAngleDeg = Range.clip(degrees, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        motor.setTargetPosition(
                zeroTicks + (int) Math.round(targetAngleDeg * getTicksPerTurretDegree()));
        if (motor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        motor.setPower(MAX_POWER);
        holding = true;
    }
    public double getTicksPerMotorRevolution() { return TICKS_PER_MOTOR_REV; }
    public double getTicksPerTurretDegree() {
        return TICKS_PER_MOTOR_REV * MOTOR_REVS_PER_TURRET_REV / 360.0;
    }
    public int getEncoderTicks() { return motor.getCurrentPosition(); }
    public double getAngleDegrees() {
        return (getEncoderTicks() - zeroTicks) / getTicksPerTurretDegree();
    }
    public double getAngularVelocityDegPerSec() {
        return motor.getVelocity() / getTicksPerTurretDegree();
    }
    public double getTargetAngle() { return targetAngleDeg; }
    public boolean isPositionMode() { return holding; }
    public boolean isAtTarget() {
        return holding && Math.abs(getAngleDegrees() - targetAngleDeg) <= ANGLE_TOLERANCE_DEG;
    }
    public Command setTargetAngleCommand(double degrees) {
        return new InstantCommand(() -> setTargetAngle(degrees));
    }
    public void stop() { disableRotation(); }

    public double getMotorPower() { return motor.getPower(); }
    public DcMotor.RunMode getRunMode() { return motor.getMode(); }
    @Override public void periodic() { /* Position control is handled by the motor controller. */ }
}
