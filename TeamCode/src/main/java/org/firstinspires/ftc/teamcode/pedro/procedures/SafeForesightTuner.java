package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import android.util.Log;
import java.util.Locale;
import java.util.UUID;

/** Independent, single-trial system identification. No follower or automatic return. */
@TeleOp(name="SafeForesightTuner", group="Test")
public class SafeForesightTuner extends LinearOpMode {
    private enum Axis { FORWARD, STRAFE, HEADING }
    private enum Test { STEP, COAST, BRAKING }
    private Axis axis=Axis.FORWARD;
    private Test test=Test.STEP;
    private double power=.20, duration=.5;
    private int direction=1, run=0;
    // Relative to trial origin; NOT obstacle detection. Allow additional physical clearance.
    private static final double DRIVE_LIMIT=24, HARD_LIMIT=36, TURN_LIMIT=2.0;
    private static final double MIN_VOLTAGE=10.5, BRAKE_TIMEOUT=3;
    private Mecanum drive;
    private PinpointLocalizer loc;
    private final String session=UUID.randomUUID().toString();
    private double x0,y0,h0,lastH,angle;
    private boolean oldA,oldX,oldY,oldUp,oldDown,oldLeft,oldRight,oldLB,oldRB;
    private static double wrap(double a){
        return Math.atan2(Math.sin(a),Math.cos(a));
    }
    private double voltage(){
        double v = Double.POSITIVE_INFINITY;
        for(VoltageSensor s:hardwareMap.voltageSensor){
            double z=s.getVoltage();
            if(Double.isFinite(z)&&z>0)
                v=Math.min(v,z);}
        return v;
    }
    private void command(double p){
        drive.drive(new DrivePowers(
                axis==Axis.FORWARD?p:0,
                axis==Axis.STRAFE?p:0,
                axis==Axis.HEADING?p:0
        ),false);
    }
    private double speed(){
        return direction*(
                axis==Axis.FORWARD?loc.twist().toVector2D().x():
                        axis==Axis.STRAFE?loc.twist().toVector2D().y():
                        loc.velocity().omega
        );
    }
    private double distance(){
        double dx=loc.pose().x()-x0;
        double dy=loc.pose().y()-y0;
        return direction*(axis==Axis.FORWARD?dx*Math.cos(h0)+dy*Math.sin(h0):
                axis==Axis.STRAFE?-dx*Math.sin(h0)+dy*Math.cos(h0):angle);
    }
    private void log(double t,String phase,double p,double v,double d,double volts){
        Log.i("FS_SAFE",String.format(Locale.US,
                "FS,%s,%d,%s,%s,%d,%.4f,%s,%.4f,%.5f,%.5f,%.3f",
                session,run,axis,test,direction,
                t,phase,p,v,d,volts)
        );
    }

    @Override public void runOpMode(){
        drive =  new Mecanum(hardwareMap,Constants.drivetrainConfig);
        try {
            drive.stop(true);
            loc = new PinpointLocalizer(hardwareMap,Constants.localizerConfig);
            telemetry.addLine("Clear test area. START does not move robot.");
            telemetry.update();
            waitForStart();
            while(opModeIsActive()){
                loc.update();
                if(gamepad1.x&&!oldX)
                    axis=Axis.values()[(axis.ordinal()+1)%3];
                if(gamepad1.y&&!oldY)
                    test=Test.values()[(test.ordinal()+1)%3];
                if(gamepad1.dpad_up&&!oldUp)
                    power=Math.min(1,power+.1);
                if(gamepad1.dpad_down&&!oldDown)
                    power=Math.max(.1, power-.1);
                if(gamepad1.dpad_right && !oldRight)
                    duration=Math.min(2, duration+.25);
                if(gamepad1.dpad_left && !oldLeft)
                    duration=Math.max(.25, duration-.25);
                if(gamepad1.left_bumper && !oldLB)
                    direction=-1;
                if(gamepad1.right_bumper && !oldRB)
                    direction=1;
                boolean start = gamepad1.a && !oldA && gamepad1.right_trigger >.8 && !gamepad1.b;

                oldA=gamepad1.a;
                oldX=gamepad1.x;
                oldY=gamepad1.y;
                oldUp=gamepad1.dpad_up;
                oldDown=gamepad1.dpad_down;
                oldLeft=gamepad1.dpad_left;
                oldRight=gamepad1.dpad_right;
                oldLB=gamepad1.left_bumper;
                oldRB=gamepad1.right_bumper;

                if(start) trial();

                telemetry.addData("Axis / test",axis+" / "+test);
                telemetry.addData("Power / seconds / sign","%.2f / %.2f / %d",power,duration,direction);
                telemetry.addData("Pose",loc.pose());
                telemetry.addData("Voltage",voltage());
                telemetry.addLine("X axis, Y test, dpad up/down power, left/right time, LB/RB sign");
                telemetry.addLine("Hold RT + press A; release RT or B aborts. Reposition manually.");
                telemetry.update();
                sleep(20);
            }
        } finally {drive.stop(true);
        }
    }
    private void trial(){
        run++;
        loc.update();
        x0=loc.pose().x();
        y0=loc.pose().y();
        h0=loc.pose().heading();
        lastH=h0;
        angle=0;

        long start=System.nanoTime();
        double release=-1,still=-1;
        String status="ABORT";
        try {
            if(loc.velocity().toVector2D().magnitude()>1||Math.abs(loc.velocity().omega)>.1) return;

            while(opModeIsActive() && !gamepad1.b && gamepad1.right_trigger>.8){
                loc.update();
                double t=(System.nanoTime()-start)/1e9;
                double h=loc.pose().heading();
                angle+=wrap(h-lastH);
                lastH=h;
                double v=speed(),d=distance(),volts=voltage();
                double travel=Math.hypot(loc.pose().x()-x0,loc.pose().y()-y0);
                if(!Double.isFinite(v)||!Double.isFinite(d)
                        ||!Double.isFinite(travel)||!Double.isFinite(h)
                        ||!Double.isFinite(volts)||volts<MIN_VOLTAGE){
                    status="INVALID";
                    break;
                }
                if(travel>=HARD_LIMIT|| Math.abs(angle)>= (axis==Axis.HEADING?TURN_LIMIT: .35)
                        ||d<-(axis==Axis.HEADING?.15:1)){
                    status="LIMIT";break;
                }
                if(axis!=Axis.HEADING && Math.abs(axis==Axis.FORWARD ?
                        -(loc.pose().x()-x0)*Math.sin(h0) + (loc.pose().y()-y0)*Math.cos(h0) :
                        (loc.pose().x()-x0)*Math.cos(h0)+(loc.pose().y()-y0)*Math.sin(h0)) > 4 ){
                    status="CROSS_AXIS";break;
                }

                if(release < 0 && (t>=duration || (axis!=Axis.HEADING&&travel>=DRIVE_LIMIT)
                        || (axis==Axis.HEADING&&Math.abs(angle)>=1.2))){
                    release=t;
                    log(t,"RELEASE",0,v,d,volts);
                    if(test==Test.BRAKING)
                        command(-.001*direction);
                    else
                        drive.stop(test==Test.STEP);
                }

                if(release<0){
                    command(power*direction);
                    log(t,"DRIVE",power*direction,v,d,volts);
                } else {
                    log(t,"STOPPING",test==Test.BRAKING ? -.001*direction : 0,v,d,volts);
                    double threshold = (axis==Axis.HEADING ?.03 : .5);
                    if(Math.abs(v)<=threshold && loc.velocity().toVector2D().magnitude()<.75
                            && Math.abs(loc.velocity().omega)<.08){
                        if(still<0) still=t;
                        if(t-still>=.15){
                            status="OK";
                            break;
                        }
                    } else
                        still=-1;
                    if(v< -threshold){
                        status="REVERSAL";break;
                    }
                    if(t-release >= BRAKE_TIMEOUT){
                        status="TIMEOUT";break;
                    }
                }

                telemetry.addData("Trial",run);
                telemetry.addData("Phase",release<0?"DRIVE":"STOPPING");
                telemetry.addData("Speed / distance","%.2f / %.2f",v,d);
                telemetry.update();
                sleep(20);
            }

        } finally {
            drive.stop(true);
            Log.i("FS_SAFE","END,"+session+","+run+","+status);
            telemetry.addData("Result",status);
            telemetry.update();
        }
    }
}

