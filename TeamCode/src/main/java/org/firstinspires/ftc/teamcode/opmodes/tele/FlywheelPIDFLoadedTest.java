package org.firstinspires.ftc.teamcode.opmodes.tele;

import android.util.Log;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import java.util.Locale;
import java.util.UUID;

@TeleOp(name="Flywheel PIDF Loaded", group="Test")
public final class FlywheelPIDFLoadedTest extends OpMode {
    // Verify these provisional limits and feed duration before testing.
    private static final double IDLE=800, MAX_SPEED=1500, MIN_VOLTAGE=10.5;
    private static final double FEED_SECONDS=2.0, SPIN_TIMEOUT=5, RECOVERY_SECONDS=2;
    private static final double[] TARGETS={950,1050,1100,1150,1250};
    private final double[] gains={0,0,0,11.7}; // Enter safe no-load candidate before arming.
    private final double[] increments={0.5,0.1,0.05,0.05};
    private final double[] limits={15,3,1,16};
    private final String[] names={"P","I","D","F"};
    private final Flywheel wheel=Flywheel.INSTANCE;
    private final Transfer transfer=Transfer.INSTANCE;
    private final Blocker blocker=Blocker.INSTANCE;
    private DcMotorEx motor, lower, upper;
    private PIDFCoefficients original;
    private enum State { STOPPED, IDLE, SPINUP, OPENING, FEEDING, RECOVERY, RESULTS }
    private State state=State.STOPPED;
    private final String session=UUID.randomUUID().toString();
    private int run=0, selected=0, targetIndex=2, tolerance=25, resultIndex=0;
    private final String[] results=new String[4];
    private double start, phaseStart, nextSample, nextTelemetry, command;
    private String status="Enter validated gains; load only when stopped";
    private double now(){return System.nanoTime()/1e9;}
    private double voltage(){double v=Double.POSITIVE_INFINITY;for(VoltageSensor s:hardwareMap.voltageSensor){double x=s.getVoltage();if(Double.isFinite(x)&&x>0)v=Math.min(v,x);}return Double.isFinite(v)?v:Double.NaN;}
    private boolean active(){return state==State.SPINUP||state==State.OPENING||state==State.FEEDING||state==State.RECOVERY;}
    @Override public void init(){
        motor=hardwareMap.get(DcMotorEx.class,"flywheel"); original=motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        wheel.init(motor);wheel.stop();
        lower=hardwareMap.get(DcMotorEx.class,"transfer1");upper=hardwareMap.get(DcMotorEx.class,"transfer2");
        transfer.init(lower,upper);blocker.init(hardwareMap.get(Servo.class,"blocker"));
        telemetry.addLine("Load four only with motors stopped and wheel stationary.");telemetry.update();
    }
    private void velocity(double v){wheel.setVelocity(v);command=v;}
    private void safeStop(){transfer.stop();wheel.stop();blocker.close();command=0;}
    private void log(String event){
        double t=now(),v=wheel.getVelocity(),volts=voltage();
        Log.i("FW_LOADED",String.format(Locale.US,"FWL,%s,%d,%.3f,%s,%.6f,%.6f,%.6f,%.6f,%.1f,%d,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%s,%s",session,run,(t-start)*1000,state.name(),gains[0],gains[1],gains[2],gains[3],TARGETS[targetIndex],tolerance,command,v,volts,motor.getCurrent(CurrentUnit.AMPS),lower.getCurrent(CurrentUnit.AMPS),upper.getCurrent(CurrentUnit.AMPS),transfer.getFeedPower(),blocker.isOpen()?"OPEN":"CLOSED",event));
    }
    private void abort(String why){boolean was=active();safeStop();if(was)log("ABORT");state=State.STOPPED;status=why;}
    private void result(String value){if(resultIndex<4)results[resultIndex++]=value;}
    @Override public void loop(){
        double t=now(),v=wheel.getVelocity(),volts=voltage();
        boolean unsafe=!Double.isFinite(v)||!Double.isFinite(volts)||volts<MIN_VOLTAGE||Math.abs(v)>MAX_SPEED||v< -50;
        if(gamepad1.b || (state!=State.STOPPED&&state!=State.RESULTS&&unsafe)){abort("Stopped / safety abort");}
        else switch(state){
            case STOPPED:
                if(gamepad1.dpadLeftWasPressed())selected=(selected+3)%4;
                if(gamepad1.dpadRightWasPressed())selected=(selected+1)%4;
                if(gamepad1.dpadUpWasPressed())gains[selected]=Math.min(limits[selected],gains[selected]+increments[selected]);
                if(gamepad1.dpadDownWasPressed())gains[selected]=Math.max(0,gains[selected]-increments[selected]);
                if(gamepad1.leftBumperWasPressed())targetIndex=(targetIndex+TARGETS.length-1)%TARGETS.length;
                if(gamepad1.rightBumperWasPressed())targetIndex=(targetIndex+1)%TARGETS.length;
                if(gamepad1.yWasPressed()){gains[0]=10;gains[1]=3;gains[2]=0;gains[3]=11.7;}
                if(gamepad2.dpadUpWasPressed())tolerance=Math.min(100,tolerance+5);
                if(gamepad2.dpadDownWasPressed())tolerance=Math.max(0,tolerance-5);
                if(gamepad1.aWasPressed()&&!unsafe&&Math.abs(v)<50){
                    wheel.setCoefficients(new PIDFCoefficients(gains[0],gains[1],gains[2],gains[3]));
                    PIDFCoefficients c=wheel.getCoefficients();gains[0]=c.p;gains[1]=c.i;gains[2]=c.d;gains[3]=c.f;
                    velocity(IDLE);phaseStart=now();state=State.IDLE;status="Wait 3 s; X to shoot";
                }break;
            case IDLE:
                if(gamepad1.xWasPressed()&&t-phaseStart>=3){run++;start=now();log("PRE_STEP");velocity(TARGETS[targetIndex]);start=now();phaseStart=start;state=State.SPINUP;log("TARGET_SET");nextSample=start+.02;}
                break;
            case SPINUP:
                if(t-phaseStart>=SPIN_TIMEOUT){abort("Spin-up timeout");break;}
                if(v>=TARGETS[targetIndex]-tolerance){log("VELOCITY_READY");blocker.open();state=State.OPENING;phaseStart=now();log("BLOCKER_OPEN");}break;
            case OPENING:
                // Match competition blocker settle timing; no second speed gate.
                if(t-phaseStart>=Blocker.SETTLE_SECONDS){transfer.setPower(1);state=State.FEEDING;phaseStart=now();log("TRANSFER_START");}break;
            case FEEDING:
                if(t-phaseStart>=FEED_SECONDS){transfer.stop();blocker.close();state=State.RECOVERY;phaseStart=now();log("TRANSFER_STOP");}break;
            case RECOVERY:
                if(t-phaseStart>=RECOVERY_SECONDS){log("COMPLETE");safeStop();state=State.RESULTS;resultIndex=0;status="Enter four outcomes on G2; X saves";}break;
            case RESULTS:
                if(gamepad2.aWasPressed())result("HIT");else if(gamepad2.dpadUpWasPressed())result("HIGH");else if(gamepad2.dpadDownWasPressed())result("LOW");else if(gamepad2.dpadLeftWasPressed())result("LEFT");else if(gamepad2.dpadRightWasPressed())result("RIGHT");else if(gamepad2.yWasPressed())result("UNKNOWN");else if(gamepad2.bWasPressed()&&resultIndex>0)resultIndex--;
                if(gamepad2.xWasPressed()&&resultIndex==4){Log.i("FW_LOADED",String.format(Locale.US,"FWR,%s,%d,%s,%s,%s,%s",session,run,results[0],results[1],results[2],results[3]));state=State.STOPPED;status="Saved; wait for complete stop before reloading";}break;
        }
        if(active()&&t>=nextSample){log("SAMPLE");nextSample=t+.02;}
        if(t>=nextTelemetry){telemetry.addData("State",state);telemetry.addData("Status",status);telemetry.addData("Run",run);telemetry.addData("PIDF","%.3f %.3f %.3f %.3f",gains[0],gains[1],gains[2],gains[3]);telemetry.addData("Selected",names[selected]);telemetry.addData("Target / actual","%.0f / %.1f",TARGETS[targetIndex],v);telemetry.addData("Tolerance",tolerance);telemetry.addData("Voltage",volts);telemetry.addData("Results entered",resultIndex);for(int i=0;i<resultIndex;i++)telemetry.addData("Pollen "+(i+1),results[i]);telemetry.addLine("G1 A idle, X shoot, B stop; stopped: dpad gains, bumpers target, Y baseline");telemetry.addLine("G2 results: A hit, dpad miss direction, Y unknown, B undo, X save");telemetry.update();nextTelemetry=t+.2;}
    }
    @Override public void stop(){try{abort("OpMode stopped");}finally{if(original!=null)wheel.setCoefficients(original);}}
}
