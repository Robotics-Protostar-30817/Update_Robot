
package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/** Align the turret forward before INIT. All angles are relative to that position. */
@TeleOp(name = "Turret Manual Test", group = "Test")
public class TurretManualTest extends OpMode {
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
        telemetry.addLine("Forward position captured; holding 0 degrees.");
        telemetry.addLine("A: Forward | D-pad: +/- 5 deg | B: Release hold");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean a = gamepad1.a;

        if (gamepad1.b) {
            turret.stop();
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

        telemetry.addData("Holding", turret.isPositionMode());
        telemetry.addData("Target angle", "%.1f deg", turret.getTargetAngle());
        telemetry.addData("Actual angle", "%.1f deg", turret.getAngleDegrees());
        telemetry.addData("Angle error", "%.1f deg", turret.getTargetAngle() - turret.getAngleDegrees());
        telemetry.addData("Encoder ticks", turret.getEncoderTicks());
        telemetry.addData("At target", turret.isAtTarget());
        telemetry.addLine("A: Forward | D-pad: +/- 5 deg | B: Release hold");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (initialized) turret.stop();
    }
}
