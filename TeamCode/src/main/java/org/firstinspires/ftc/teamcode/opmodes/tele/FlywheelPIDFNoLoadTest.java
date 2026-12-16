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

/** Empty robot only. Verify redesigned wheel is rated for the speed ceiling. */
@TeleOp(name="Flywheel PIDF No Load", group="Test")
public final class FlywheelPIDFNoLoadTest extends OpMode {
    private static final String TAG="FW_PIDF";
    private static final double IDLE=800, MAX_MEASURED=1500, MIN_VOLTAGE=10.5;
    private static final double[] TARGETS={800,950,1050,1100,1150,1250};
    private final Flywheel wheel=Flywheel.INSTANCE;
    private DcMotorEx motor;
    private PIDFCoefficients original;
    private enum State { STOPPED, IDLE, STEP }
    private State state=State.STOPPED;
    private final String session=UUID.randomUUID().toString();
    private int run=0, targetIndex=3, selected=3;
    private final double[] gains={0,0,0,11.7};
    private final double[] increments={0.5,0.1,0.05,0.05};
    private final double[] limits={15,3,1,16};
    private final String[] names={"P","I","D","F"};
    private double idleStart, stepStart, nextSample, nextTelemetry, command;
    private String status="Stopped; empty robot, verify guards";
    private boolean pA,pB,pX,pY,pUp,pDown,pLeft,pRight,pLB,pRB;
    private double now(){return System.nanoTime()/1e9;}
    private double voltage(){
        double v=Double.POSITIVE_INFINITY;
        for(VoltageSensor s:hardwareMap.voltageSensor){double x=s.getVoltage();if(Double.isFinite(x)&&x>0)v=Math.min(v,x);}
        return Double.isFinite(v)?v:Double.NaN;
    }
    @Override public void init(){
        motor=hardwareMap.get(DcMotorEx.class,"flywheel");
        original=motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        wheel.init(motor); wheel.stop();
        Transfer.INSTANCE.init(hardwareMap.get(DcMotorEx.class,"transfer1"),hardwareMap.get(DcMotorEx.class,"transfer2"));
        Blocker.INSTANCE.init(hardwareMap.get(Servo.class,"blocker"));
        telemetry.addLine("Empty robot. A idle, X test, B stop. Edit only while stopped.");telemetry.update();
    }
    private void apply(){
        wheel.setCoefficients(new PIDFCoefficients(gains[0],gains[1],gains[2],gains[3]));
        PIDFCoefficients c=wheel.getCoefficients(); gains[0]=c.p;gains[1]=c.i;gains[2]=c.d;gains[3]=c.f;
    }
    private void setVelocity(double v){wheel.setVelocity(v);command=v;}
    private void log(double t,double v,double volts,String event){
        double amps=motor.getCurrent(CurrentUnit.AMPS);
        Log.i(TAG,String.format(Locale.US,"FW,%s,%d,%.3f,%s,%.6f,%.6f,%.6f,%.6f,%.1f,%.1f,%.3f,%.3f,%.3f,%s",
                session,run,(t-stepStart)*1000,state.name(),gains[0],gains[1],gains[2],gains[3],TARGETS[targetIndex],command,v,volts,amps,event));
    }
    private void halt(String reason){
        wheel.stop();command=0;state=State.STOPPED;status=reason;
    }
    @Override public void loop(){
        double t=now(), v=wheel.getVelocity(), volts=voltage();
        boolean a=gamepad1.a&&!pA,b=gamepad1.b&&!pB,x=gamepad1.x&&!pX,y=gamepad1.y&&!pY;
        boolean up=gamepad1.dpad_up&&!pUp,down=gamepad1.dpad_down&&!pDown,left=gamepad1.dpad_left&&!pLeft,right=gamepad1.dpad_right&&!pRight;
        boolean lb=gamepad1.left_bumper&&!pLB,rb=gamepad1.right_bumper&&!pRB;
        pA=gamepad1.a;pB=gamepad1.b;pX=gamepad1.x;pY=gamepad1.y;pUp=gamepad1.dpad_up;pDown=gamepad1.dpad_down;pLeft=gamepad1.dpad_left;pRight=gamepad1.dpad_right;pLB=gamepad1.left_bumper;pRB=gamepad1.right_bumper;
        boolean unsafe=!Double.isFinite(v)||!Double.isFinite(volts)||volts<MIN_VOLTAGE||Math.abs(v)>MAX_MEASURED||v< -50;
        if(gamepad1.b || (state!=State.STOPPED&&unsafe)){
            if(state==State.STEP)log(t,v,volts,"ABORT");
            halt(gamepad1.b?"Manual stop":"Safety stop: voltage/velocity");
        }else if(state==State.STOPPED){
            if(left)selected=(selected+3)%4;if(right)selected=(selected+1)%4;
            if(up)gains[selected]=Math.min(limits[selected],gains[selected]+increments[selected]);
            if(down)gains[selected]=Math.max(0,gains[selected]-increments[selected]);
            if(lb)targetIndex=(targetIndex+TARGETS.length-1)%TARGETS.length;
            if(rb)targetIndex=(targetIndex+1)%TARGETS.length;
            if(y){gains[0]=10;gains[1]=3;gains[2]=0;gains[3]=11.7;}
            if(a&&!unsafe&&Math.abs(v)<50){apply();setVelocity(IDLE);idleStart=now();state=State.IDLE;status="Idle; wait 3 s then X";}
        }else if(state==State.IDLE){
            if(x&&t-idleStart>=3){
                run++;stepStart=now();state=State.STEP;
                log(stepStart,v,volts,"PRE_STEP");
                setVelocity(TARGETS[targetIndex]);stepStart=now();
                log(stepStart,v,volts,"TARGET_SET");nextSample=stepStart+0.02;status="Recording 5 seconds";
            }
        }else if(state==State.STEP){
            if(t>=nextSample){log(t,v,volts,"SAMPLE");nextSample=t+0.02;}
            if(t-stepStart>=5){log(t,v,volts,"COMPLETE");setVelocity(IDLE);idleStart=now();state=State.IDLE;status="Complete; X repeats after 3 s; B edits";}
        }
        if(t>=nextTelemetry){
            telemetry.addData("State",state);telemetry.addData("Status",status);telemetry.addData("Run",run);
            telemetry.addData("Selected",names[selected]);telemetry.addData("PIDF","%.3f %.3f %.3f %.3f",gains[0],gains[1],gains[2],gains[3]);
            telemetry.addData("Test target",TARGETS[targetIndex]);telemetry.addData("Command / actual","%.0f / %.1f",command,v);telemetry.addData("Voltage","%.2f",volts);
            telemetry.addLine("STOPPED: dpad L/R coefficient, U/D adjust; LB/RB target; Y baseline");
            telemetry.addLine("A idle; X run/repeat; B stop (wait for coast-down)");telemetry.update();nextTelemetry=t+0.2;
        }
    }
    @Override public void stop(){
        try{if(state==State.STEP)log(now(),wheel.getVelocity(),voltage(),"ABORT");}
        finally{wheel.stop();if(original!=null)wheel.setCoefficients(original);}
    }
}
