
package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.subsystems.Flywheel;

/**
 * Manual power/encoder test for ONE goBILDA Yellow Jacket
 * Planetary Gear Motor.
 *
 * A: Start flywheel
 * B: Stop flywheel
 * D-pad Up: Increase velocity by V_step
 * D-pad Down: Decrease velocity by V_step
 *
 * D-pad right: Increase P by P_step
 * D-pad left: Decrease P by P_step
 *
 * Motor rated speed: 6000 RPM
 * Belt ratio: 1:1
 *
 * This test does not operate the turret, hood, or feeder.
 */
@TeleOp(name = "Flywheel Manual Test", group = "Test")
public final class FlywheelManualTest extends OpMode {

    // Must match the FTC Robot Configuration.
    private static final String MOTOR_NAME = "flywheel";
    private static final double V_STEP = 50;
    private static final double P_step = 0.1;
    private final Flywheel flywheel = Flywheel.INSTANCE;
    private double selectedVelocity = 1100;
    private double verror=0;
    private double selectedP;
    private double default_f = 12.5;

    PIDFCoefficients coefficients;

    private boolean running = false;

    //private DcMotor.RunMode default_mode = DcMotor.RunMode.RUN_USING_ENCODER;

    @Override
    public void init() {

        DcMotorEx motor =
                hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        flywheel.init(motor);
        flywheel.stop();
        coefficients = Flywheel.INSTANCE.getCoefficients();
        selectedP= coefficients.p;
        running = false;

        telemetry.addLine("Flywheel Manual Test");
        telemetry.addLine("Yellow Jacket 6000 RPM");
        telemetry.addLine("Belt Ratio: 1:1");
        telemetry.addLine("");
        telemetry.addLine("A: START");
        telemetry.addLine("B: STOP");
        telemetry.addLine("D-pad Up/Down: Adjust Velocity by 50  Ticks/Sec");
        telemetry.addLine("D-pad left / right : Adjust P by 0.1");
        telemetry.update();
    }

    @Override
    public void loop() {

        if (gamepad1.dpadUpWasPressed())
            selectedVelocity = Math.min(2500, selectedVelocity+V_STEP);
        if (gamepad1.dpadDownWasPressed())
            selectedVelocity = Math.max(1000, selectedVelocity-V_STEP);

        if (gamepad1.dpadRightWasPressed())
            selectedP = Math.min(15, selectedP+P_step);
        if (gamepad1.dpadLeftWasPressed())
            selectedP = Math.max(0, selectedP-P_step);

        //start flywheel
        if (gamepad1.aWasPressed()){
            running = true;
            PIDFCoefficients cof = new PIDFCoefficients(selectedP,coefficients.i, coefficients.d, default_f);
            flywheel.setCoefficients(cof);
            flywheel.setVelocity(selectedVelocity);
        }

        // Stop flywheel.
        if (gamepad1.bWasPressed()) {
            running = false;
            flywheel.stop();
        }

        flywheel.periodic();

        verror = selectedVelocity- flywheel.getVelocity();

        // Driver Station telemetry.
        telemetry.addLine("=== FLYWHEEL MANUAL TEST ===");

        telemetry.addData(
                "Flywheel",
                running ? "RUNNING" : "STOPPED"
        );

        telemetry.addData("RunMode","%s",flywheel.getRunMode());

        telemetry.addData(
                "Selected Velocity",
                "%.2f",
                selectedVelocity
        );

        telemetry.addData("Selected p","%.2f", selectedP);

        telemetry.addData(
                "Encoder Velocity",
                "%.1f ticks/sec",
                flywheel.getVelocity()
        );

        telemetry.addData("Velocity Error", "%.1f ticks/sec", verror);

        telemetry.addData(
                "Encoder Ticks/Rev",
                "%.2f",
                flywheel.getTicksPerRevolution()
        );

        telemetry.addData(
                "Motor RPM",
                "%.0f",
                flywheel.getMotorRPM()
        );

        telemetry.addData(
                "Flywheel RPM (1:1)",
                "%.0f",
                flywheel.getFlywheelRPM()
        );

        telemetry.addData(
                "Nominal Motor RPM",
                "%.0f",
                Flywheel.RATED_MOTOR_RPM
        );

        PIDFCoefficients coefficients = Flywheel.INSTANCE.getCoefficients();

        telemetry.addData("kP", coefficients.p);
        telemetry.addData("kI", coefficients.i);
        telemetry.addData("kD", coefficients.d);
        telemetry.addData("kF", coefficients.f);
        telemetry.addLine("");

        telemetry.addLine("A: START   B: STOP");
        telemetry.addLine("D-pad Up/Down: Adjust Velocity");
        telemetry.addLine("D-pad Right/Left: Adjust P by 0.1");

        telemetry.update();
    }

    @Override
    public void stop() {
        running = false;
        flywheel.stop();
    }
}
