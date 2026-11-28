package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/** Stationary test. Feed cycles are not sensor-confirmed pollen counts. */
@TeleOp(name="Recovery Shooting Test", group="Test")
public final class RecoveryShootingTest extends OpMode {
    private static final int POLLEN_COUNT = 2;
    private static final double TARGET_VELOCITY = 1100;
    private double target = TARGET_VELOCITY;
    private static final double V_STEP = 25;
    private static final double INITIAL_STABLE_SECONDS = 2.0;
    private static final double RECOVERY_STABLE_SECONDS = 0.50;
    private static final double SHOT_DETECTION_VELOCITY = 1050;

    private static final double FULL_POWER = 1.0;
    private static final double RECOVERY_POWER = 0.0;

    private static final double MAX_FEED_SECONDS = 2.0;
    private static final double RECOVERY_TIMEOUT = 3.0;

    //private static final double RECOVERY_STABLE_SECONDS = 0.50;
    private static final double FINISH_SETTLE_SECONDS = 0.50;
    private static final double INITIAL_LOW_POWER = 0.0;//0.2
    private static final double INITIAL_PULSE_SECONDS = 0.8;
    private static final double WARMUP_SECONDS = 1.5;
    private static final double TOLERANCE = 25;
    private static final double STABLE_SECONDS = 0.20;
    private static final double MIN_RECOVERY_SECONDS = 0.20;
    private static final double READY_TIMEOUT = 5.0;
    private static final double VOLLEY_TIMEOUT = 15.0;

    private final Flywheel flywheel = Flywheel.INSTANCE;
    private final Blocker blocker = Blocker.INSTANCE;
    private final Transfer transfer = Transfer.INSTANCE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime spin = new ElapsedTime();
    private final ElapsedTime stage = new ElapsedTime();
    private final ElapsedTime volley = new ElapsedTime();
    private final ElapsedTime request = new ElapsedTime();
    private double firstTargetTime = Double.NaN;
    private double targetToX = Double.NaN;
    private double targetToFeed = Double.NaN;
    private double velocityAtX = Double.NaN;
    private enum State { STOPPED, SPINNING, WAIT_READY, OPENING, FULL_FEED, RECOVERING , FINISHING}
    private State state = State.STOPPED;
    private double lowPower = INITIAL_LOW_POWER, pulseSeconds = INITIAL_PULSE_SECONDS;
    private double stableSince = -1, lastDuration = Double.NaN, lastRequestDuration = Double.NaN;
    private double lastWarmup = Double.NaN, fullFeedTime = 0;
    private final double[] before = new double[POLLEN_COUNT];
    private final double[] minimum = new double[POLLEN_COUNT];
    private final double[] recovery = new double[POLLEN_COUNT];
    private int completed = 0;
    private boolean pA,pX,pY,pUp,pDown,pLeft,pRight;
    private String status = "Stopped", result = "No trial";

    @Override public void init() {
        flywheel.init(hardwareMap.get(DcMotorEx.class,"flywheel"));
        flywheel.stop();
        transfer.init(hardwareMap.get(DcMotorEx.class,"transfer1"), hardwareMap.get(DcMotorEx.class,"transfer2"));
        blocker.init(hardwareMap.get(Servo.class,"blocker"));
        resetTrial();
    }
    private void resetTrial() {
        completed=0; fullFeedTime=0;
        lastDuration=lastRequestDuration=lastWarmup=Double.NaN;
        java.util.Arrays.fill(before,Double.NaN);
        java.util.Arrays.fill(minimum,Double.NaN);
        java.util.Arrays.fill(recovery,Double.NaN);
    }
    private boolean active() { return state==State.WAIT_READY || state==State.OPENING || feeding(); }
    private boolean feeding() { return state==State.FULL_FEED || state==State.RECOVERING; }
    private boolean ready(double v) {
        if (!Double.isFinite(v) || Math.abs(v-TARGET_VELOCITY)>TOLERANCE) { stableSince=-1; return false; }
        if (stableSince<0) stableSince=clock.seconds();
        return clock.seconds()-stableSince>=STABLE_SECONDS;
    }

    private boolean initialReady(double v) {

        if (!Double.isFinite(v)
                || Math.abs(v - TARGET_VELOCITY) > TOLERANCE) {

            stableSince = -1;
            return false;
        }

        if (stableSince < 0) {
            stableSince = clock.seconds();
        }

        return clock.seconds() - stableSince
                >= INITIAL_STABLE_SECONDS;
    }
    private void beginPulse(double v) {
       // if (completed==0) { volley.reset(); lastWarmup=spin.seconds(); }
        if (completed == 0) {

            volley.reset();
            lastWarmup = spin.seconds();

            targetToFeed = Double.isNaN(firstTargetTime)
                    ? Double.NaN
                    : spin.seconds() - firstTargetTime;
        }
        before[completed]=minimum[completed]=v;
        stableSince=-1;
        stage.reset();
        transfer.setPower(FULL_POWER);
        state=State.FULL_FEED;
        status="Full feed cycle "+(completed+1);
    }
    private void finish(String reason, boolean stopWheel) {
        boolean wasActive=active();
        if (feeding()) {
            lastDuration=volley.seconds();
            if(state==State.FULL_FEED) fullFeedTime+=stage.seconds();
        }
        if(wasActive) { lastRequestDuration=request.seconds(); result=reason; }
        transfer.stop();
        blocker.close();
        if(stopWheel) flywheel.stop();
        state=stopWheel?State.STOPPED:State.SPINNING;
        stableSince=-1; status=reason;
    }
    @Override public void loop() {
        double v=flywheel.getVelocity();//current real time v
        if (state == State.SPINNING
                || state == State.WAIT_READY
                || state == State.OPENING) {

            if (Double.isNaN(firstTargetTime)
                    && Double.isFinite(v)
                    && v >= target) {

                firstTargetTime = spin.seconds();
            }
        }
        if(gamepad1.b) finish("Emergency stop",true);
        else if(gamepad1.y && !pY && active()) finish("Operator ended trial",true);
        else if(state!=State.STOPPED && !Double.isFinite(v)) finish("Invalid encoder",true);
        else if(feeding() && volley.seconds()>=VOLLEY_TIMEOUT) finish("Volley timeout",true);
        else {
            if(!active()) {
                if(gamepad1.dpad_up&&!pUp) pulseSeconds=Math.min(2.0,pulseSeconds+0.025);
                if(gamepad1.dpad_down&&!pDown) pulseSeconds=Math.max(0.05,pulseSeconds-0.025);
                //if(gamepad1.dpad_right&&!pRight) lowPower=Math.min(0.5,Math.round((lowPower+0.05)*100)/100.0);
                //if(gamepad1.dpad_left&&!pLeft) lowPower=Math.max(0,Math.round((lowPower-0.05)*100)/100.0);
                if (gamepad1.dpad_right && !pUp) target = Math.min(2500.0, target + V_STEP);
                if (gamepad1.dpad_left && !pDown) target = Math.max(900, target - V_STEP);

                if(gamepad1.a&&!pA&&state==State.STOPPED) {
                    flywheel.setVelocity(target); spin.reset(); stableSince=-1;
                    firstTargetTime = Double.NaN;
                    targetToX = Double.NaN;
                    targetToFeed = Double.NaN;
                    velocityAtX = Double.NaN;
                    state=State.SPINNING;
                }
                if(gamepad1.x&&!pX&&state==State.SPINNING) {
                    resetTrial();
                    velocityAtX = v;

                    targetToX = Double.isNaN(firstTargetTime)
                            ? Double.NaN
                            : spin.seconds() - firstTargetTime;
                    request.reset(); stage.reset();

                    state=State.WAIT_READY; result="Running";
                }
            }
            switch(state) {
                case SPINNING:
                    status=ready(v)&&spin.seconds()>=WARMUP_SECONDS?"Ready: X to shoot":"Warming up";
                    break;
                case WAIT_READY:
                    status="Waiting for warm-up and velocity";
                    if(stage.seconds()>=READY_TIMEOUT) finish("Ready timeout",true);
                    else if(ready(v)&&spin.seconds()>=WARMUP_SECONDS) { blocker.open(); stage.reset(); state=State.OPENING; }
                    break;
                case OPENING:
                    status="Opening blocker";
                    if(stage.seconds()>=READY_TIMEOUT) finish("Opening timeout",true);
                    else if(blocker.isReady()&&stage.seconds()>=Blocker.SETTLE_SECONDS&&ready(v)) beginPulse(v);
                    break;
                    /*
                case FULL_FEED:
                    minimum[completed] = Math.min(minimum[completed], v);
                    if (v <= SHOT_DETECTION_VELOCITY) {
                        fullFeedTime += stage.seconds();
                        transfer.stop();
                        completed++;
                        stage.reset();
                        stableSince = -1;
                        if (completed >= POLLEN_COUNT) {
                            state = State.FINISHING;
                        } else {
                            state = State.RECOVERING;
                        }
                    } else if (stage.seconds() >= MAX_FEED_SECONDS) {
                        finish("Shot detection timeout", true);
                    }
                    break;*/

                case FULL_FEED:
                    minimum[completed]=Math.min(minimum[completed],v);
                    if(stage.seconds()>=pulseSeconds) {
                        fullFeedTime+=stage.seconds(); completed++;
                        if(completed>=POLLEN_COUNT) {
                            // Prevent finish() from adding the last pulse twice.
                            state=State.RECOVERING;
                            finish("All feed cycles completed",true);
                        } else {
                            transfer.setPower(lowPower); stage.reset(); stableSince=-1; state=State.RECOVERING;
                            status="Recovering after cycle "+completed;
                        }
                    }
                    break;
                case RECOVERING:
                    minimum[completed-1]=Math.min(minimum[completed-1],v);
                    if(stage.seconds()>=RECOVERY_TIMEOUT) { recovery[completed-1]=stage.seconds(); finish("Recovery timeout",true); }
                    else if(ready(v)&&stage.seconds()>=MIN_RECOVERY_SECONDS) {
                        recovery[completed-1]=stage.seconds(); beginPulse(v);
                    }
                    break;
                    /*
                case RECOVERING:

                    minimum[completed - 1] =
                            Math.min(minimum[completed - 1], v);

                    if (stage.seconds() >= RECOVERY_TIMEOUT) {

                        finish("Recovery timeout", true);

                    } else if (ready(v)
                            && stage.seconds() >= MIN_RECOVERY_SECONDS) {

                        recovery[completed - 1] = stage.seconds();

                        beginPulse(v);
                    }

                    break;
                case FINISHING:

                    if (stage.seconds() >= FINISH_SETTLE_SECONDS) {
                        finish("Shooting completed", false);
                    }

                    break;*/
                default: break;
            }
        }
        pA=gamepad1.a;pX=gamepad1.x;pY=gamepad1.y;pUp=gamepad1.dpad_up;pDown=gamepad1.dpad_down;pLeft=gamepad1.dpad_left;pRight=gamepad1.dpad_right;
        telemetry.addData("State",state); telemetry.addData("Status",status);
        telemetry.addData("Target / actual ticks/sec","%.0f / %.1f",target,v);
        telemetry.addData("Full pulse / recovery power","%.3f s / %.2f",pulseSeconds,lowPower);
        telemetry.addData("Feed cycles completed","%d / %d",completed,POLLEN_COUNT);
        telemetry.addData("Blocker",blocker.isOpen()?"OPEN":"CLOSED");
        telemetry.addData("Feed power",transfer.getFeedPower());
        telemetry.addData("Volley elapsed",feeding()?volley.seconds():lastDuration);
        telemetry.addData("Last feed duration (s)",lastDuration);
        telemetry.addData("Warm-up A to first feed (s)",lastWarmup);
        telemetry.addData("X to finish (s)",lastRequestDuration);
        telemetry.addData("A to target (s)",
                "%.3f", firstTargetTime);

        telemetry.addData("Time since target (s)",
                "%.3f",
                state == State.SPINNING
                        && !Double.isNaN(firstTargetTime)
                        ? spin.seconds() - firstTargetTime
                        : Double.NaN);

        telemetry.addData("Target to X (s)",
                "%.3f", targetToX);

        telemetry.addData("Target to first feed (s)",
                "%.3f", targetToFeed);

        telemetry.addData("Velocity at X",
                "%.1f", velocityAtX);
        telemetry.addData("Full power time (s)",fullFeedTime);
        telemetry.addData("Result",result);
        for(int i=0;i<POLLEN_COUNT;i++) telemetry.addData("Cycle "+(i+1),"before %.0f min %.0f recovery %.3f s",before[i],minimum[i],recovery[i]);
        telemetry.addLine("A spin | X volley | Y finish early | B stop");
        //telemetry.addLine("Up/down pulse +/-25ms | Left/right recovery power +/-0.05");
        telemetry.addLine(
                "Up/down pulse +/-50ms | Left/right recovery power +/-0.05"
        );
        telemetry.update();
    }
    @Override public void stop() { finish("OpMode stopped",true);
        //finish("All feed cycles completed", false);
    }
}
