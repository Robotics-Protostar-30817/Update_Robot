package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.IntakeRamp;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

@TeleOp(name = "Intake Ramp Manual Test", group = "Test")
public class IntakeManualTest extends OpMode {
    private final IntakeRamp ramp = IntakeRamp.INSTANCE;
    private final Transfer transfer = Transfer.INSTANCE;
    private final ElapsedTime settleTimer = new ElapsedTime();
    private enum State { RAISED, LOWERED, FEED, COLLECTING }
    private State state = State.RAISED;
    private double power = 0.60;
    private boolean prevA, prevB, prevX, prevY, prevUp, prevDown;
    private boolean rampInitialized, transferInitialized;

    private double delta =0.01;
    @Override public void init() {
        transfer.init(hardwareMap.get(DcMotorEx.class, "transfer1"),
                hardwareMap.get(DcMotorEx.class, "transfer2"));
        transferInitialized = true;
        ramp.init(hardwareMap.get(Servo.class, "ramp"));
        rampInitialized = true;
        state = State.RAISED;
        power = 0.60;
        showTelemetry();
    }

    @Override public void loop() {

        if (gamepad1.bWasPressed()) {
            stopCollecting();
        }else if (gamepad1.dpadUpWasPressed()){
            double pos = ramp.getPosition();
            ramp.setPosition(pos+delta);
        }else if (gamepad1.dpadDownWasPressed()){
            double pos = ramp.getPosition();
            ramp.setPosition(pos-delta);
        } else if (gamepad1.xWasPressed()) {
            ramp.lower();
        } else if (gamepad1.yWasPressed()) {
            ramp.raise();
        } else if (gamepad1.aWasPressed()) {
            transfer.setPower(power);
            state = State.FEED;
        }
        double oldPower = power;
        if (gamepad1.dpadLeftWasPressed()) power = Math.min(1.0, power - 0.10);
        if (gamepad1.dpadRightWasPressed()) power = Math.max(0.10, power + 0.10);
        if (state == State.FEED) {
            transfer.setPower(power);
        }
        showTelemetry();
    }

    private void stopCollecting() {
        transfer.stop();
        ramp.raise();
        state = State.RAISED;
    }

    private void showTelemetry() {
        telemetry.addData("State", state);
        telemetry.addData("Ramp position (commanded)", "%.3f", ramp.getPosition());
        telemetry.addData("Ramp lowered (commanded)", ramp.isLowered());
        telemetry.addData("Ramp ready (timed)", ramp.isReady());
        telemetry.addData("Selected power", "%.2f", power);
        telemetry.addData("Lower motor power", "%.2f", transfer.getIntakePower());
        telemetry.addData("Upper motor power", "%.2f", transfer.getFeedPower());
        telemetry.addData("Lower velocity (ticks/s)", "%.1f", transfer.getVelocity1());
        telemetry.addData("Upper velocity (ticks/s)", "%.1f", transfer.getVelocity2());
        telemetry.addLine("A: Collect | B: Stop and raise");
        telemetry.addLine("X: Lower only | Y: Raise | D-pad up/down: Power");
        telemetry.update();
    }

    @Override public void stop() {
        try {
            if (transferInitialized) transfer.stop();
        } finally {
            if (rampInitialized) ramp.raise();
        }
    }
}
