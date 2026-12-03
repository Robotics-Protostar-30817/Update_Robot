
package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utility.FlywheelConfig;

/** Open-loop diagnostic: encoder is read only, never used to control power. */
@TeleOp(name = "Flywheel Manual Test", group = "Test")
public final class FlywheelManualTest extends OpMode {
    private static final String MOTOR_NAME = "flywheel";
    private static final double POWER_STEP = 0.10;
    private static final double MAX_POWER = 0.60;
    private static final double MAX_SECONDS = 5.0;
    private static final double MAX_VELOCITY = 2500;
    private static final double MIN_VOLTAGE = 10.0;
    private DcMotorEx motor;
    private double selectedPower = 0.20;
    private boolean running;
    private double peakVelocity, peakCurrent, minVoltage;
    private final ElapsedTime timer = new ElapsedTime();
    private String status = "Ready";

    @Override public void init() {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        minVoltage = Double.NaN;
        telemetry.addLine("OPEN LOOP: no pollen; keep clear of flywheel");
        telemetry.addLine("A start, B stop, D-pad up/down select power while stopped");
        telemetry.update();
    }

    @Override public void loop() {
        double voltage = Double.POSITIVE_INFINITY;
        int index = 0;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            telemetry.addData("Voltage sensor " + (++index), "%.2f V", v);
            if (Double.isFinite(v) && v > 0) voltage = Math.min(voltage, v);
        }
        if (!Double.isFinite(voltage)) voltage = Double.NaN;
        double velocity = motor.getVelocity();
        double current = motor.getCurrent(CurrentUnit.AMPS);
        if (running) {
            peakVelocity = Math.max(peakVelocity, Math.abs(velocity));
            peakCurrent = Math.max(peakCurrent, current);
            if (Double.isFinite(voltage)) minVoltage = Math.min(minVoltage, voltage);
        }
        if (gamepad1.b) halt("Driver stop");
        else if (running) {
            if (!Double.isFinite(voltage) || voltage < MIN_VOLTAGE) halt("Low / invalid voltage");
            else if (!Double.isFinite(velocity) || Math.abs(velocity) >= MAX_VELOCITY) halt("Velocity limit / invalid reading");
            else if (timer.seconds() >= MAX_SECONDS) halt("5-second test complete");
        } else {
            if (gamepad1.dpadUpWasPressed()) selectedPower = Math.min(MAX_POWER, selectedPower + POWER_STEP);
            if (gamepad1.dpadDownWasPressed()) selectedPower = Math.max(0.10, selectedPower - POWER_STEP);
            if (gamepad1.aWasPressed()) {
                if (!Double.isFinite(voltage) || voltage < MIN_VOLTAGE) status = "Start refused: low / invalid voltage";
                else if (!Double.isFinite(velocity) || Math.abs(velocity) > 50) status = "Wait for flywheel to stop";
                else {
                    peakVelocity = 0; peakCurrent = 0; minVoltage = voltage;
                    timer.reset(); running = true; status = "Running";
                    motor.setPower(selectedPower);
                }
            }
        }
        telemetry.addData("Status", status);
        telemetry.addData("Mode", motor.getMode());
        telemetry.addData("Selected / applied power", "%.2f / %.2f", selectedPower, motor.getPower());
        telemetry.addData("Encoder velocity", "%.1f ticks/sec", velocity);
        telemetry.addData("Encoder position", motor.getCurrentPosition());
        telemetry.addData("Motor RPM (28 ticks/rev)", "%.0f", velocity * 60 / FlywheelConfig.TICKS_PER_REV);
        telemetry.addData("Motor current", "%.2f A", current);
        telemetry.addData("Minimum hub voltage now", "%.2f V", voltage);
        telemetry.addData("Test minimum voltage", "%.2f V", minVoltage);
        telemetry.addData("Test peak velocity", "%.1f ticks/sec", peakVelocity);
        telemetry.addData("Test peak current", "%.2f A", peakCurrent);
        telemetry.addLine("A start | B stop | Up/down power (stopped only)");
        telemetry.update();
    }
    private void halt(String reason) {
        motor.setPower(0); running = false; status = reason;
    }
    @Override public void stop() {
        if (motor != null) halt("OpMode stopped");
    }
}
