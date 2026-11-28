package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/** Stationary continuous-feed timing test. Load only with wheel stopped. */
@TeleOp(name = "Continuous Shooting Test Two", group = "Test")
public final class ContinuousShootingTestTwo extends OpMode {
    private static final double INITIAL_VELOCITY = 1200;
    private static final double MIN_VELOCITY = 500;
    // Provisional test ceiling: verify mechanical rating before increasing.
    private static final double MAX_VELOCITY = 2500;
    private static final double VELOCITY_STEP = 25;
    private static final double TOLERANCE = 25;
    private static final double STABLE_SECONDS = 0.20;
    private static final double READY_TIMEOUT = 5.0;
    private static final double MAX_FEED_SECONDS = 6.0;
    private double feedPower = 1.0;
    private double lastFeedPower = Double.NaN;
    private DcMotorEx motor;
    private PIDFCoefficients original, applied;
    private final double[] gains = new double[4];
    private final String[] gainNames = {"P", "I", "D", "F"};
    private int selectedGain = 0;
    private boolean pLeft, pRight, pLB, pRB, pStart, pBack, pLT, pRT;
    private String tuningStatus = "Original PIDF";
    private double minVoltage = Double.NaN, peakCurrent = Double.NaN;
    private String lastPIDF = "--";

    private final Flywheel flywheel = Flywheel.INSTANCE;
    private final Blocker blocker = Blocker.INSTANCE;
    private final Transfer transfer = Transfer.INSTANCE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime stageTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private enum State { STOPPED, SPINNING, WAIT_READY, OPENING, FEEDING }
    private State state = State.STOPPED;
    private double target = INITIAL_VELOCITY, stableSince = -1;
    private double lastDuration = Double.NaN, lastTarget = Double.NaN;
    private double before = Double.NaN, minimum = Double.NaN, end = Double.NaN;
    private String result = "No test yet", status = "Stopped";
    private boolean pA, pX, pY, pUp, pDown;

    @Override public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.init(motor);
        original = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        applied = original;
        resetGains();
        flywheel.stop();
        transfer.init(hardwareMap.get(DcMotorEx.class, "transfer1"),
                hardwareMap.get(DcMotorEx.class, "transfer2"));
        blocker.init(hardwareMap.get(Servo.class, "blocker"));
        telemetry.addLine("Verify safe speed, feed direction and blocker clearance.");
        telemetry.update();
    }

    private void resetGains() {
        gains[0] = original.p;
        gains[1] = original.i;
        gains[2] = original.d;
        gains[3] = original.f;
    }

    private String gainText() {
        return String.format("P=%.4f I=%.4f D=%.4f F=%.4f", gains[0], gains[1], gains[2], gains[3]);
    }

    private double batteryVoltage() {
        double v = Double.POSITIVE_INFINITY;
        for (com.qualcomm.robotcore.hardware.VoltageSensor sensor : hardwareMap.voltageSensor) {
            double reading = sensor.getVoltage();
            if (Double.isFinite(reading) && reading > 0) v = Math.min(v, reading);
        }
        return Double.isFinite(v) ? v : Double.NaN;
    }

    // Edit only with motor stopped. START applies; BACK restores original.
    private void tune() {
        if (gamepad1.left_bumper && !pLB) selectedGain = (selectedGain + 3) % 4;
        if (gamepad1.right_bumper && !pRB) selectedGain = (selectedGain + 1) % 4;
        double step = Math.max(0.01, Math.abs(gains[selectedGain]) * 0.05);
        if (gamepad1.left_trigger > 0.5 && !pLT) {
            gains[selectedGain] = Math.max(0, gains[selectedGain] - step);
            tuningStatus = "Edited; press START to apply";
        }
        if (gamepad1.right_trigger > 0.5 && !pRT) {
            gains[selectedGain] += step;
            tuningStatus = "Edited; press START to apply";
        }
        try {
            if (gamepad1.back && !pBack) {
                motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original);
                resetGains();
                applied = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
                tuningStatus = "Original restored";
            } else if (gamepad1.start && !pStart) {
                motor.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
                applied = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
                tuningStatus = "Custom PIDF applied";
            }
        } catch (RuntimeException e) {
            tuningStatus = "PIDF write failed: " + e.getMessage();
        }
    }

    private boolean ready(double actual) {
        if (state == State.STOPPED || !Double.isFinite(actual)
                || Math.abs(actual - target) > TOLERANCE) {
            stableSince = -1;
            return false;
        }
        if (stableSince < 0) stableSince = clock.seconds();
        return clock.seconds() - stableSince >= STABLE_SECONDS;
    }

    private void finish(String reason, boolean stopWheel) {
        boolean feeding = state == State.FEEDING;
        boolean pending = state == State.WAIT_READY || state == State.OPENING;
        if (feeding) {
            lastDuration = feedTimer.seconds();
            end = flywheel.getVelocity();
            if (Double.isFinite(end)) minimum = Math.min(minimum, end);
            result = reason;
        } else if (pending) {
            result = reason + " (no feed started)";
        }
        transfer.stop();
        blocker.close();
        if (stopWheel) flywheel.stop();
        state = stopWheel ? State.STOPPED : State.SPINNING;
        stableSince = -1;
        status = reason;
    }

    @Override public void loop() {
        double actual = flywheel.getVelocity();
        boolean active = state == State.WAIT_READY || state == State.OPENING || state == State.FEEDING;
        if (gamepad1.b) {
            finish("Emergency stop", true);
        } else if (gamepad1.y && !pY && active) {
            finish("Operator ended test", false);
        } else if (state != State.STOPPED && !Double.isFinite(actual)) {
            finish("Invalid encoder reading", true);
        } else {
            if (!active) {
                double old = target;
                if (gamepad1.dpad_left && !pLeft) feedPower = Math.max(0.1, Math.round((feedPower - 0.1)*10)/10.0);
                if (gamepad1.dpad_right && !pRight) feedPower = Math.min(1.0, Math.round((feedPower + 0.1)*10)/10.0);
                if (state == State.STOPPED && Math.abs(actual) <= 10 && !gamepad1.a) tune();
                if (gamepad1.dpad_up && !pUp) target = Math.min(MAX_VELOCITY, target + VELOCITY_STEP);
                if (gamepad1.dpad_down && !pDown) target = Math.max(MIN_VELOCITY, target - VELOCITY_STEP);
                if (gamepad1.a && !pA && state == State.STOPPED) {
                    flywheel.setVelocity(target);
                    state = State.SPINNING;
                    stableSince = -1;
                    status = "Spinning up";
                } else if (state == State.SPINNING && old != target) {
                    flywheel.setVelocity(target);
                    stableSince = -1;
                }
                if (state == State.SPINNING && gamepad1.x && !pX) {
                    state = State.WAIT_READY;
                    stageTimer.reset();
                    status = "Waiting for velocity";
                }
            }
            boolean atSpeed = ready(actual);
            switch (state) {
                case WAIT_READY:
                    if (atSpeed) {
                        blocker.open();
                        stageTimer.reset();
                        state = State.OPENING;
                        status = "Opening blocker";
                    } else if (stageTimer.seconds() >= READY_TIMEOUT) finish("Spin-up timeout", true);
                    break;
                case OPENING:
                    if (blocker.isReady() && stageTimer.seconds() >= Blocker.SETTLE_SECONDS && atSpeed) {
                        lastTarget = target;
                        lastFeedPower = feedPower;
                        lastPIDF = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER).toString();
                        minVoltage = batteryVoltage();
                        peakCurrent = motor.getCurrent(CurrentUnit.AMPS);
                        before = minimum = actual;
                        end = lastDuration = Double.NaN;
                        result = "Test running";
                        feedTimer.reset();
                        transfer.setPower(feedPower);
                        state = State.FEEDING;
                        status = "Feeding: press Y after last pollen exits";
                    } else if (stageTimer.seconds() >= READY_TIMEOUT) finish("Opening/speed timeout", true);
                    break;
                case FEEDING:
                    minimum = Math.min(minimum, actual);
                    double v = batteryVoltage();
                    double amps = motor.getCurrent(CurrentUnit.AMPS);
                    if (Double.isFinite(v)) minVoltage = Double.isFinite(minVoltage) ? Math.min(minVoltage, v) : v;
                    if (Double.isFinite(amps)) peakCurrent = Double.isFinite(peakCurrent) ? Math.max(peakCurrent, amps) : amps;
                    // Keep blocker open and feed continuously, even during RPM dips.
                    if (feedTimer.seconds() >= MAX_FEED_SECONDS) finish("Feed safety timeout", true);
                    break;
                case SPINNING:
                    status = atSpeed ? "Ready: press X" : "Spinning up / recovering";
                    break;
                default: break;
            }
        }
        pA = gamepad1.a; pX = gamepad1.x; pY = gamepad1.y;
        pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;
        pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right;
        pLB = gamepad1.left_bumper; pRB = gamepad1.right_bumper;
        pLT = gamepad1.left_trigger > 0.5; pRT = gamepad1.right_trigger > 0.5;
        pStart = gamepad1.start; pBack = gamepad1.back;
        telemetry.addData("Feed setting / last trial", "%.1f / %.1f", feedPower, lastFeedPower);
        telemetry.addData("Battery / min trial V", "%.2f / %.2f", batteryVoltage(), minVoltage);
        telemetry.addData("Flywheel current / peak A", "%.2f / %.2f", motor.getCurrent(CurrentUnit.AMPS), peakCurrent);
        telemetry.addData("Original PIDF", original);
        telemetry.addData("Applied PIDF", applied);
        telemetry.addData("Edited PIDF", gainText());
        telemetry.addData("Selected gain", gainNames[selectedGain]);
        telemetry.addData("Tuning", tuningStatus);
        telemetry.addData("Last trial PIDF", lastPIDF);
        telemetry.addLine("Left/right: feed power +/-0.1");
        telemetry.addLine("Stopped: LB/RB select gain; LT/RT edit; START apply; BACK restore");
        telemetry.addData("State", state);
        telemetry.addData("Status", status);
        telemetry.addData("Target / actual ticks/sec", "%.0f / %.1f", target, actual);
        telemetry.addData("Blocker", blocker.isOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Upper feed power", transfer.getFeedPower());
        telemetry.addData("Feed elapsed (s)", state == State.FEEDING ? String.format("%.3f", feedTimer.seconds()) : "--");
        telemetry.addData("Last result", result);
        telemetry.addData("Test target (ticks/sec)", lastTarget);
        telemetry.addData("Last feed duration (s)", "%.3f", lastDuration);
        telemetry.addData("Before / minimum / end", "%.1f / %.1f / %.1f", before, minimum, end);
        telemetry.addData("Maximum observed drop (ticks/sec)", "%.1f", before - minimum);
        telemetry.addLine("A spin | X shoot | Y finish | B stop all");
        telemetry.addLine("D-pad up/down: +/-25 ticks/sec (outside shooting)");
        telemetry.update();
    }

    @Override public void stop() {
        try { finish("OpMode stopped", true); }
        finally {
            if (motor != null && original != null)
                motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, original);
        }
    }
}
