package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

import dev.nextftc.hardware.impl.MotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Full Robot Test", group = "Test")
public class FullRobotTest extends LinearOpMode {

    private static final double POWER_STEP = 0.05;
    private static final double SERVO_STEP = 0.005;
    private static final double VELOCITY_STEP = 50.0;

    private static final double SPINUP_TIME = 1.0;

    // Shooter
    private double shooterPower = 0.30;
    private double targetVelocity = 0.0;

    private boolean shooterRunning = false;
    private boolean velocityControlEnabled = false;

    private ElapsedTime shooterTimer = new ElapsedTime();

    // Servo
    private double servoPosition = 0.5;

    // Button edge detection
    private boolean previousShooterUp = false;
    private boolean previousShooterDown = false;
    private boolean previousX = false;
    private boolean previousRightBumper = false;
    private boolean previousDpadLeft = false;
    private boolean previousDpadRight = false;

    @Override
    public void runOpMode() {

        // =========================================
        // INITIALIZE SHOOTER
        // =========================================

        DcMotorEx flywheel =
                hardwareMap.get(DcMotorEx.class, "flywheel");

        Shooter.INSTANCE.init(flywheel);
        Shooter.INSTANCE.stop();

        // =========================================
        // INITIALIZE TRANSFER
        // =========================================

        DcMotorEx transferMotor1 =
                hardwareMap.get(DcMotorEx.class, "transfer1");

        DcMotorEx transferMotor2 =
                hardwareMap.get(DcMotorEx.class, "transfer2");

        Transfer.INSTANCE.init(transferMotor1, transferMotor2);
        Transfer.INSTANCE.stop();

        // =========================================
        // INITIALIZE SERVO
        // =========================================

        Servo servo =
                hardwareMap.get(Servo.class, "servo");

        servo.setPosition(servoPosition);

        // =========================================
        // INITIALIZE DRIVETRAIN
        // =========================================

        MotorEx leftFront =
                Drivetrain.INSTANCE.getLeftFrontMotor();

        MotorEx rightFront =
                Drivetrain.INSTANCE.getRightFrontMotor();

        MotorEx leftBack =
                Drivetrain.INSTANCE.getLeftBackMotor();

        MotorEx rightBack =
                Drivetrain.INSTANCE.getRightBackMotor();

        // Raw motors for current readings
        DcMotorEx lfCurrentMotor =
                hardwareMap.get(DcMotorEx.class, "leftFront");

        DcMotorEx rfCurrentMotor =
                hardwareMap.get(DcMotorEx.class, "rightFront");

        DcMotorEx lbCurrentMotor =
                hardwareMap.get(DcMotorEx.class, "leftBack");

        DcMotorEx rbCurrentMotor =
                hardwareMap.get(DcMotorEx.class, "rightBack");

        telemetry.addLine("FULL ROBOT TEST INITIALIZED");
        telemetry.addLine("Drive: Left stick = Move");
        telemetry.addLine("Drive: Right stick X = Turn");
        telemetry.addLine("Shooter: A = Start, B = Stop");
        telemetry.addLine("Shooter: D-pad Up/Down = Adjust");
        telemetry.addLine("Transfer: Hold Y = Run at 1.0");
        telemetry.addLine("Servo: D-pad Left/Right");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =========================================
            // DRIVETRAIN
            // =========================================

            double speedMultiplier = 1.0;

            double y = -gamepad1.left_stick_y * speedMultiplier;
            double x = gamepad1.left_stick_x * speedMultiplier;
            double rotation = gamepad1.right_stick_x * speedMultiplier;

            double lfPower = y + x + rotation;
            double rfPower = y - x - rotation;
            double lbPower = y - x + rotation;
            double rbPower = y + x - rotation;

            double denominator = Math.max(
                    1.0,
                    Math.max(
                            Math.max(Math.abs(lfPower), Math.abs(rfPower)),
                            Math.max(Math.abs(lbPower), Math.abs(rbPower))
                    )
            );

            lfPower /= denominator;
            rfPower /= denominator;
            lbPower /= denominator;
            rbPower /= denominator;

            leftFront.setPower(lfPower);
            rightFront.setPower(rfPower);
            leftBack.setPower(lbPower);
            rightBack.setPower(rbPower);

            // =========================================
            // SHOOTER START
            // =========================================

            if (gamepad1.a && !shooterRunning) {

                shooterRunning = true;
                velocityControlEnabled = false;

                // Initial open-loop spin-up
                Shooter.INSTANCE.setPower(shooterPower);

                shooterTimer.reset();
            }

            // =========================================
            // INITIAL VELOCITY CALIBRATION
            // =========================================

            if (shooterRunning && !velocityControlEnabled
                    && shooterTimer.seconds() >= SPINUP_TIME) {

                targetVelocity = flywheel.getVelocity();

                if (targetVelocity > 0) {

                    // Switch to closed-loop velocity control
                    velocityControlEnabled = true;

                    Shooter.INSTANCE.setVelocity(targetVelocity);
                }
            }

            // =========================================
            // SHOOTER VELOCITY ADJUSTMENT
            // =========================================

            if (gamepad1.dpad_up && !previousShooterUp) {

                if (shooterRunning && velocityControlEnabled) {

                    targetVelocity += VELOCITY_STEP;

                    Shooter.INSTANCE.setVelocity(targetVelocity);

                } else {

                    shooterPower = Math.min(
                            1.0, shooterPower + POWER_STEP
                    );

                    if (shooterRunning) {
                        Shooter.INSTANCE.setPower(shooterPower);
                    }
                }
            }

            if (gamepad1.dpad_down && !previousShooterDown) {

                if (shooterRunning && velocityControlEnabled) {

                    targetVelocity = Math.max(
                            0.0, targetVelocity - VELOCITY_STEP
                    );

                    Shooter.INSTANCE.setVelocity(targetVelocity);

                } else {

                    shooterPower = Math.max(
                            0.0, shooterPower - POWER_STEP
                    );

                    if (shooterRunning) {
                        Shooter.INSTANCE.setPower(shooterPower);
                    }
                }
            }

            // =========================================
            // TRANSFER
            // =========================================

            if (gamepad1.y) {
                Transfer.INSTANCE.setPower(1.0);
            } else {
                Transfer.INSTANCE.stop();
            }

            // =========================================
            // SERVO
            // =========================================

            if (gamepad1.dpad_right && !previousDpadRight) {
                servoPosition += SERVO_STEP;
            }

            if (gamepad1.dpad_left && !previousDpadLeft) {
                servoPosition -= SERVO_STEP;
            }

            servoPosition = Math.max(
                    0.0, Math.min(1.0, servoPosition)
            );

            servo.setPosition(servoPosition);

            // =========================================
            // STOP SHOOTER
            // =========================================

            if (gamepad1.b) {

                shooterRunning = false;
                velocityControlEnabled = false;
                targetVelocity = 0.0;

                Shooter.INSTANCE.stop();
            }

            // =========================================
            // DIRECTION CONTROLS
            // =========================================

            if (gamepad1.x && !previousX) {

                shooterRunning = false;
                velocityControlEnabled = false;
                targetVelocity = 0.0;

                Shooter.INSTANCE.toggleDirection();
            }

            if (gamepad1.right_bumper && !previousRightBumper) {
                //Transfer.INSTANCE.toggleDirection();
            }

            // =========================================
            // UPDATE BUTTON STATES
            // =========================================

            previousShooterUp = gamepad1.dpad_up;
            previousShooterDown = gamepad1.dpad_down;

            previousDpadLeft = gamepad1.dpad_left;
            previousDpadRight = gamepad1.dpad_right;

            previousX = gamepad1.x;
            previousRightBumper = gamepad1.right_bumper;

            // =========================================
            // PERIODIC
            // =========================================

            Shooter.INSTANCE.periodic();
            Transfer.INSTANCE.periodic();

            // =========================================
            // TELEMETRY
            // =========================================

            telemetry.addLine("===== DRIVETRAIN =====");

            telemetry.addData("Left Front Power", "%.2f", lfPower);
            telemetry.addData("Right Front Power", "%.2f", rfPower);
            telemetry.addData("Left Back Power", "%.2f", lbPower);
            telemetry.addData("Right Back Power", "%.2f", rbPower);

            telemetry.addLine("");
            telemetry.addLine("===== DRIVE CURRENT (AMPS) =====");

            telemetry.addData("Left Front Current",
                    "%.2f A", lfCurrentMotor.getCurrent(CurrentUnit.AMPS));

            telemetry.addData("Right Front Current",
                    "%.2f A", rfCurrentMotor.getCurrent(CurrentUnit.AMPS));

            telemetry.addData("Left Back Current",
                    "%.2f A", lbCurrentMotor.getCurrent(CurrentUnit.AMPS));

            telemetry.addData("Right Back Current",
                    "%.2f A", rbCurrentMotor.getCurrent(CurrentUnit.AMPS));

            telemetry.addLine("");
            telemetry.addLine("===== SERVO =====");

            telemetry.addData("Position", "%.3f", servoPosition);

            telemetry.addLine("");
            telemetry.addLine("===== SHOOTER =====");

            telemetry.addData("Status",
                    shooterRunning ? "RUNNING" : "STOPPED");

            telemetry.addData("Control Mode",
                    velocityControlEnabled ? "VELOCITY PIDF" : "SPINNING UP");

            telemetry.addData("Spin-up Power", "%.2f", shooterPower);

            telemetry.addData("Target Velocity",
                    "%.1f ticks/sec", targetVelocity);

            double actualVelocity = Shooter.INSTANCE.getVelocity();

            telemetry.addData("Actual Velocity",
                    "%.1f ticks/sec", actualVelocity);

            telemetry.addData("Velocity Error",
                    "%.1f ticks/sec",
                    velocityControlEnabled
                            ? targetVelocity - actualVelocity : 0.0);

            telemetry.addData("Actual Motor Power",
                    "%.2f", flywheel.getPower());

            telemetry.addData("At Target Speed",
                    velocityControlEnabled && Shooter.INSTANCE.isAtSpeed());

            telemetry.addData("Direction",
                    Shooter.INSTANCE.getDirection());

            telemetry.addLine("");
            telemetry.addLine("===== TRANSFER =====");

            telemetry.addData("Status",
                    gamepad1.y ? "RUNNING" : "STOPPED");

            telemetry.addData("Power",
                    gamepad1.y ? "1.00" : "0.00");

            telemetry.addData("Motor 1 Velocity",
                    "%.1f ticks/sec", Transfer.INSTANCE.getVelocity1());

            telemetry.addData("Motor 2 Velocity",
                    "%.1f ticks/sec", Transfer.INSTANCE.getVelocity2());

           // telemetry.addData("Direction",
             //       Transfer.INSTANCE.getDirection());

            telemetry.update();
        }

        // =========================================
        // STOP EVERYTHING
        // =========================================

        Shooter.INSTANCE.stop();
        Transfer.INSTANCE.stop();

        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);
    }
}