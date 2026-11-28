package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/** Stationary continuous-feed timing test. Load only with wheel stopped. */
@TeleOp(name = "Continuous Shooting Test", group = "Test")
public final class ContinuousShootingTest extends OpMode {
    private static final double INITIAL_VELOCITY = 1300;//ticks per second
    private static final double MIN_VELOCITY = 500;
    // Provisional test ceiling: verify mechanical rating before increasing.
    private static final double MAX_VELOCITY = 2500;
    private static final double VELOCITY_STEP = 50;
    private static final double TOLERANCE = 25;
    private static final double STABLE_SECONDS = 0.20;
    private static final double READY_TIMEOUT = 5.0;
    private static final double MAX_FEED_SECONDS = 6.0;
    private static final double FEED_POWER = 1.0;

    private static final double ADJUST_POWER = 0.5;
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

    private PIDFCoefficients coefficients;

    @Override public void init() {
        flywheel.init(hardwareMap.get(DcMotorEx.class, "flywheel"));
        flywheel.stop();
        transfer.init(hardwareMap.get(DcMotorEx.class, "transfer1"),
                hardwareMap.get(DcMotorEx.class, "transfer2"));
        blocker.init(hardwareMap.get(Servo.class, "blocker"));
        telemetry.addLine("Verify safe speed, feed direction and blocker clearance.");
        telemetry.update();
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
                        before = minimum = actual;
                        end = lastDuration = Double.NaN;
                        result = "Test running";
                        feedTimer.reset();
                        transfer.setPower(FEED_POWER);
                        state = State.FEEDING;
                        status = "Feeding: press Y after last pollen exits";
                    } else if (stageTimer.seconds() >= READY_TIMEOUT) finish("Opening/speed timeout", true);
                    break;
                case FEEDING:
                    minimum = Math.min(minimum, actual);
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

    @Override public void stop() { finish("OpMode stopped", true); }
}
