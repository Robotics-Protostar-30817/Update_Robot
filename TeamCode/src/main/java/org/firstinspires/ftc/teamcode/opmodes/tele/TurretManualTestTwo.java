
package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/** Align the turret forward before INIT. All angles are relative to that position. */
@TeleOp(name = "Turret Manual Test Two", group = "Test")
public class TurretManualTestTwo extends OpMode {
    private final Turret turret = Turret.INSTANCE;
    private boolean lastLeft, lastRight, lastA;
    private boolean initialized;
    private static final double STEP_DEG = 15.0;

    @Override
    public void init() {
        initialized = false;
        turret.init(hardwareMap.get(DcMotorEx.class, "turret"));
        initialized = true;
        lastLeft = lastRight = lastA = false;
        telemetry.addLine("Forward position captured; passive BRAKE, no powered movement.");
        telemetry.addLine("A: Active forward | D-pad: +/- 15 deg | B: Passive AUTO mode");
        telemetry.update();
    }

    @Override
    public void init_loop() { showTelemetry(); }

    @Override
    public void start() {
        turret.disableRotation();
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastA = gamepad1.a;
    }

    @Override
    public void loop() {
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean a = gamepad1.a;

        if (gamepad1.b) {
            turret.disableRotation();
        } else if (a && !lastA) {
            turret.holdForward();
        } else if (left && !lastLeft) {
            double base = turret.isPositionMode() ? turret.getTargetAngle() : turret.getAngleDegrees();
            turret.setTargetAngle(base - STEP_DEG);
        } else if (right && !lastRight) {
            double base = turret.isPositionMode() ? turret.getTargetAngle() : turret.getAngleDegrees();
            turret.setTargetAngle(base + STEP_DEG);
        }
        lastLeft = left;
        lastRight = right;
        lastA = a;

        showTelemetry();
    }

    private void showTelemetry() {
        telemetry.addData("Mode", turret.isPositionMode() ? "TELE active" : "AUTO passive");
        telemetry.addData("Motor mode", turret.getRunMode());
        telemetry.addData("Motor power command", "%.2f", turret.getMotorPower());
        telemetry.addData("Limits", "%.1f / %.1f", Turret.MIN_ANGLE_DEG, Turret.MAX_ANGLE_DEG);
        telemetry.addData("Angular velocity", "%.2f deg/s", turret.getAngularVelocityDegPerSec());
        telemetry.addData("Holding", turret.isPositionMode());
        telemetry.addData("Target angle", "%.1f deg", turret.getTargetAngle());
        telemetry.addData("Actual angle", "%.1f deg", turret.getAngleDegrees());
        telemetry.addData("Angle error", "%.1f deg", turret.getTargetAngle() - turret.getAngleDegrees());
        telemetry.addData("Encoder ticks", turret.getEncoderTicks());
        telemetry.addData("At target", turret.isAtTarget());
        telemetry.addLine("A: Active forward | D-pad: +/- 15 deg | B: Passive AUTO mode");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (initialized) turret.stop();
    }
}
