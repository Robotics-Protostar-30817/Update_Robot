package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;

/** Tests the blocker alone, without running the shooter or transfer. */
@TeleOp(name = "Blocker Manual Test", group = "Test")
public class BlockerManualTest extends OpMode {
    private final Blocker blocker = Blocker.INSTANCE;
    private boolean previousA, previousB;
    private boolean initialized;

    @Override
    public void init() {
        blocker.init(hardwareMap.get(Servo.class, "blocker"));
        initialized = true;
        showTelemetry();
    }

    @Override
    public void loop() {
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;

        // Close takes priority if both buttons are pressed.
        if (b) {
            if (!previousB) blocker.close();
        } else if (a && !previousA) {
            blocker.open();
        }

        previousA = a;
        previousB = b;
        showTelemetry();
    }

    private void showTelemetry() {
        telemetry.addLine("A: Open | B: Close");
        telemetry.addData("Commanded state", blocker.isOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Commanded position", "%.3f", blocker.getPosition());
        telemetry.addData("Open position", "%.3f", Blocker.OPEN_POSITION);
        telemetry.addData("Closed position", "%.3f", Blocker.CLOSED_POSITION);
        telemetry.addData("Timer ready", blocker.isReady());
        telemetry.addData("Settle time (s)", "%.2f", Blocker.SETTLE_SECONDS);
        telemetry.addLine("Ready is timer-based, not physical servo feedback.");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (initialized) blocker.close();
    }
}
