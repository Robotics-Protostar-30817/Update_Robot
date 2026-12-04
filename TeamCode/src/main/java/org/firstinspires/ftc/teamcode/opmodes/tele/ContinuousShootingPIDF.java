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
@TeleOp(name = "Continuous Shooting Test PIDF Tuning", group = "Test")
public final class ContinuousShootingPIDF extends OpMode {
    private static final double INITIAL_VELOCITY = 1000;//ticks per second
    private static final double MIN_VELOCITY = 800;
    // Provisional test ceiling: verify mechanical rating before increasing.
    private static final double MAX_VELOCITY = 2500;
    private static final double VELOCITY_STEP = 5;
    private static final double TOLERANCE = 25;

    private static final double STABLE_SECONDS = 0.20;
    private static final double READY_TIMEOUT = 5.0;
    private static final double MAX_FEED_SECONDS = 6.0;
    private static final double FEED_POWER = 1.0;
    private static final double SlOW_POWER = 0.5;

    private final Flywheel flywheel = Flywheel.INSTANCE;
    private final Blocker blocker = Blocker.INSTANCE;
    private final Transfer transfer = Transfer.INSTANCE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime stageTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private enum State { STOPPED, SPINNING, WAIT_READY, OPENING, FEEDING }
    private State state = State.STOPPED;
    private double verror=0;
    private double selectedP;
    private double selectedF;
    private double p_step = 0.005;
    private double f_step = 0.01;
    private final double MAX_P = 15;
    private final double Default_P=10;
    private final double Default_I =3;
    private final double Default_D =0;
    private double Default_F = 11.7;
    private boolean DorF=true;
    private double target = INITIAL_VELOCITY, stableSince = -1;
    private double lastDuration = Double.NaN, lastTarget = Double.NaN;
    private double before = Double.NaN, minimum = Double.NaN, end = Double.NaN;
    private String result = "No test yet", status = "Stopped";
    //private boolean pA, pX, pY, pUp, pDown;

   //private PIDFCoefficients coefficients = Flywheel.INSTANCE.getCoefficients();

    @Override public void init() {
        flywheel.init(hardwareMap.get(DcMotorEx.class, "flywheel"));
        flywheel.stop();
        transfer.init(hardwareMap.get(DcMotorEx.class, "transfer1"),
                hardwareMap.get(DcMotorEx.class, "transfer2"));
        blocker.init(hardwareMap.get(Servo.class, "blocker"));
        //coefficients = Flywheel.INSTANCE.getCoefficients();
        selectedP= Default_P;
        selectedF = Default_F;
        flywheel.setCoefficients(new PIDFCoefficients(selectedP,Default_I, Default_D, selectedF));
        telemetry.addLine("Verify safe speed, feed direction and blocker clearance.");
        telemetry.update();
    }

    private boolean ready(double actual) {
        if (actual>target) return true;
        if (state == State.STOPPED || !Double.isFinite(actual)
                || Math.abs(actual - target) > TOLERANCE) {
            stableSince = -1;
            return false;
        }
        if (stableSince < 0) stableSince = clock.seconds();
        return clock.seconds() - stableSince >= STABLE_SECONDS;
    }

    private void finish(String reason, boolean stop) {
        //boolean feeding = state == State.FEEDING;
        //boolean pending = state == State.OPENING;
        //if (feeding) {
        //    lastDuration = feedTimer.seconds();
        //    end = flywheel.getVelocity();
        //    if (Double.isFinite(end)) minimum = Math.min(minimum, end);
        //    result = reason;
        //} else if (pending) {
        //    result = reason + " (no feed started)";
        //}
        if (stop) flywheel.stop();
        blocker.close();
        transfer.stop();
        state = stop ? State.STOPPED : State.SPINNING;
        stableSince = -1;
        status = reason;
    }

    @Override public void loop() {
        boolean active = state == State.OPENING;
        if (gamepad1.bWasPressed()) {
            finish("Emergency stop",true);
        } else if (gamepad1.yWasPressed() && active) {
            finish("Operator ended test",false);
        } else {
            if (!active) {
                double old = target;
                if (gamepad1.dpadUpWasPressed()) target = Math.min(MAX_VELOCITY, target + VELOCITY_STEP);
                if (gamepad1.dpadDownWasPressed()) target = Math.max(MIN_VELOCITY, target - VELOCITY_STEP);
                if (gamepad1.leftStickButtonWasPressed()) {
                    DorF = !DorF;
                }
                if (DorF) {
                    if (gamepad1.dpadRightWasPressed()) {
                        double step = Math.max(0.1, Math.abs(selectedP) * p_step);
                        selectedP = Math.min(MAX_P, selectedP + step);
                    }
                    if (gamepad1.dpadLeftWasPressed()) {
                        double step = Math.min(0.01, Math.abs(selectedP) * p_step);
                        selectedP = Math.min(Default_P, selectedP - step);
                    }
                }else{
                    if (gamepad1.dpadRightWasPressed()) {
                        //double step = Math.max(0.01, Math.abs(selectedP) * p_step);
                        selectedF = Math.min(16, selectedF+f_step);
                    }
                    if (gamepad1.dpadLeftWasPressed()) {
                        //double step = Math.min(0.01, Math.abs(selectedP) * p_step);
                        selectedF = Math.min(9, selectedF- f_step);
                    }
                }
                if (gamepad1.aWasPressed() && state == State.STOPPED) {
                   // transfer.setPower(SlOW_POWER);
                    stageTimer.reset();
                    flywheel.setCoefficients(new PIDFCoefficients(selectedP,Default_I, Default_D,selectedF));
                    flywheel.setVelocity(target);
                    state = State.SPINNING;
                    stableSince = -1;
                    status = "Spinning up";
                } else if (state == State.SPINNING && old != target) {
                    flywheel.setVelocity(target);
                    stableSince = -1;
                }
                //double actual = flywheel.getVelocity();
                if (state == State.SPINNING && ready(flywheel.getVelocity())) {
                    blocker.open();
                    transfer.setPower(FEED_POWER);
                    stageTimer.reset();
                    state = State.OPENING;
                    //double actual = flywheel.getVelocity();
                    before = minimum = flywheel.getVelocity();
                    end = lastDuration = Double.NaN;
                    status = "Opening blocker and feed";
                    //state = State.WAIT_READY;
                    //stageTimer.reset();
                    //status = "Velocity Ready";
                }
            }
            //boolean atSpeed = ready(actual);
            //switch (state) {
                //case WAIT_READY:
                   // if (atSpeed){
                //        blocker.open();
                //        stageTimer.reset();
                //        state = State.OPENING;
                //        status = "Opening blocker";
                    //} else if (stageTimer.seconds() >= READY_TIMEOUT) finish("Spin-up timeout", true);
                //    break;
                //case OPENING:
                //    if (blocker.isReady() && stageTimer.seconds() >= Blocker.SETTLE_SECONDS && atSpeed) {
                //        lastTarget = target;
                //        before = minimum = actual;
                //        end = lastDuration = Double.NaN;
                //        result = "Test running";
                //        feedTimer.reset();
                //        transfer.setPower(FEED_POWER);
                //        state = State.FEEDING;
                //        status = "Feeding: press Y after last pollen exits";
                //    } else if (stageTimer.seconds() >= READY_TIMEOUT) finish("Opening/speed timeout", true);
                //    break;
                //case FEEDING:
                //    minimum = Math.min(minimum, actual);
                    // Keep blocker open and feed continuously, even during RPM dips.
                //    if (feedTimer.seconds() >= MAX_FEED_SECONDS) finish("Feed safety timeout", true);
                 //   break;
                //case SPINNING:
                //    status = atSpeed ? "Ready: press X" : "Spinning up / recovering";
                //    break;
                //default: break;
            //}
        }

        PIDFCoefficients coefficients = Flywheel.INSTANCE.getCoefficients();
        telemetry.addData("State", state);
        telemetry.addData("Status", status);
        telemetry.addData("Time","%.2f",stageTimer.seconds());
        telemetry.addData("Target / actual ticks/sec", "%.0f / %.1f", target, flywheel.getVelocity());
        telemetry.addData("Blocker", blocker.isOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Upper feed power", transfer.getFeedPower());
        telemetry.addData("Feed elapsed (s)", state == State.FEEDING ? String.format("%.3f", feedTimer.seconds()) : "--");
        telemetry.addData("Last result", result);
        telemetry.addData("Test target (ticks/sec)", lastTarget);
        telemetry.addData("Target P","%.3f", selectedP);
        telemetry.addData("Target F", "%.3f",selectedF);
        telemetry.addData("Last feed duration (s)", "%.3f", lastDuration);
        telemetry.addData("Before / minimum / end", "%.1f / %.1f / %.1f", before, minimum, end);
        telemetry.addData("Maximum observed drop (ticks/sec)", "%.1f", before - minimum);
        telemetry.addData("kP", coefficients.p);
        telemetry.addData("kI", coefficients.i);
        telemetry.addData("kD", coefficients.d);
        telemetry.addData("kF", coefficients.f);
        telemetry.addLine("");
        telemetry.addData("DorF",DorF);
        telemetry.addLine("A spin | X shoot | Y finish | B stop all");
        telemetry.addLine("D-pad up/down: +/-25 ticks/sec (outside shooting)");
        telemetry.update();
    }

    @Override public void stop() { finish("OpMode stopped",true); }
}
