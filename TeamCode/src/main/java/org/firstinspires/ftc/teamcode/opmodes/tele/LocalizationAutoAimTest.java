package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import android.util.Log;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.CellTarget;
import org.firstinspires.ftc.teamcode.pedro.auto.BlueShootingArea;
import org.firstinspires.ftc.teamcode.pedro.auto.RedShootingArea;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.utility.*;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

@TeleOp(name="Localization Aim Calibration", group="Test")
public class LocalizationAutoAimTest extends NextFTCOpMode {
    // Enable only after verifying pose, turret sign/gearing and physical clearance.
    private static final boolean FIELD_VERIFIED = true;//change to turn after validating turret angle
    private boolean blue = false;
    // Reset marks: robot center, facing +X (RED) or -X (BLUE).
    private static final double RESET_X=7.25;
    private static final double RESET_Y = 9.5;
    private static final double PIVOT_FORWARD = -1.625, PIVOT_LEFT = 0;
    // Conservative circumscribed base radius plus small margin; verify attachments.
    private static final double ROBOT_MARGIN = 10.5;
    private static final double DRIVE_SCALE = .30, TURRET_SIGN = 1;
    private static final double FEED_SECONDS = .5, VELOCITY_TOL = 25;

    private static final double default_velocity = 1100;
    private final Turret turret = Turret.INSTANCE;
    private final Flywheel flywheel = Flywheel.INSTANCE;
    private final Transfer transfer = Transfer.INSTANCE;
    private final Blocker blocker = Blocker.INSTANCE;
    private final ElapsedTime still = new ElapsedTime(), stable = new ElapsedTime(), stage = new ElapsedTime();
    private Follower follower;
    private Pose previous;
    private boolean localized, armed, inBand, ready, pendingResult;
    private double velocity = default_velocity;
    private double distance, angle, shotDistance, shotVelocity, shotActual, shotAngle, shotX, shotY, shotHeading;
    private CellTarget shotTarget = CellTarget.NONE;
    private CellTarget lastTarget = CellTarget.NONE;
    private double incidence, shotIncidence;
    private int shotNumber;
    private enum State { IDLE, OPENING, FEEDING }
    private State state = State.IDLE;
    public LocalizationAutoAimTest() {
        addComponents(new SubsystemComponent(turret, flywheel, transfer, blocker));
    }


    @Override public void onInit() {
        follower = Constants.create(hardwareMap);
        turret.init(hardwareMap.get(DcMotorEx.class,"turret"));
        flywheel.init(hardwareMap.get(DcMotorEx.class,"flywheel"));
        transfer.init(hardwareMap.get(DcMotorEx.class,"transfer1"),hardwareMap.get(DcMotorEx.class,"transfer2"));
        blocker.init(hardwareMap.get(Servo.class,"blocker"));
        stopShot();
        Log.i("AIM_CAL", "shot,cell,x,y,heading_deg,pivot_distance_in,turret_deg,incidence_deg,target_ticks_s,actual_ticks_s,result");
        telemetry.addLine("Align turret forward before INIT. LB RED / RB BLUE before reset. X" +
                " sets pose at reset mark.");
        telemetry.update();
    }

    public Pose resetPose(){
        double x = blue?144-RESET_X:RESET_X;
        double y = blue?RESET_Y:144-RESET_Y;
        double heading = blue?270:90;
        return PoseFactory.degrees().of(x,y,heading);
    }
    @Override public void onUpdate() {
        double f=dz(-gamepad1.left_stick_y), l=dz(-gamepad1.left_stick_x), r=dz(-gamepad1.right_stick_x);
        boolean sticksStill=f==0 && l==0 && r==0;
        follower.manual(f*DRIVE_SCALE,l*DRIVE_SCALE,r*DRIVE_SCALE);
        follower.update();
        Pose p=follower.pose();
        if (state==State.IDLE && !armed && sticksStill) {
            if (gamepad1.leftBumperWasPressed() && blue) {blue=false; localized=false;}
            if (gamepad1.rightBumperWasPressed() && !blue) {blue=true; localized=false;}
        }
        if (gamepad1.xWasPressed() && sticksStill && !armed && state==State.IDLE) {
            //follower.setPose(PoseFactory.degrees().of(blue?132:12,RESET_Y,blue?180:0));
            follower.setPose(resetPose());
            follower.update(); p=follower.pose(); localized=true; previous=null; still.reset();
        }
        boolean finite=p!=null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading());
        // Require repeated small pose changes as well as centered sticks.
        if (!sticksStill || !finite || previous==null || Math.hypot(p.x()-previous.x(),p.y()-previous.y())>.05 || Math.abs(wrap(p.heading()-previous.heading()))>Math.toRadians(.3)) still.reset();
        previous=p;
        if (state==State.IDLE) {
            if (gamepad1.dpadUpWasPressed()) {velocity=Math.min(2500,velocity+25); inBand=false;}
            if (gamepad1.dpadDownWasPressed()) {velocity=Math.max(1000,velocity-25); inBand=false;}
        }
        CellTarget target = finite && localized
                ? (blue ? BlueShootingArea.selectTarget(p) : RedShootingArea.selectTarget(p))
                : CellTarget.NONE;
        if (target != lastTarget) {
            if (state != State.IDLE) stopShot();
            inBand=false; lastTarget=target;
        }
        boolean front=false, reachable=false;
        distance=angle=incidence=Double.NaN;
        if (target != CellTarget.NONE) {
            double h=p.heading();
            double px=p.x()+PIVOT_FORWARD*Math.cos(h)-PIVOT_LEFT*Math.sin(h);
            double py=p.y()+PIVOT_FORWARD*Math.sin(h)+PIVOT_LEFT*Math.cos(h);
            double dx=target.x-px, dy=target.y-py;
            distance=Math.hypot(dx,dy);
            angle=Math.toDegrees(wrap(Math.atan2(dy,dx)-h))*TURRET_SIGN;
            incidence=Math.toDegrees(Math.atan2(Math.abs(dx),-dy*target.facingY));
            //boolean clearance=p.x()>=(blue?72+ROBOT_MARGIN:ROBOT_MARGIN)
            //        && p.x()<=(blue?144-ROBOT_MARGIN:72-ROBOT_MARGIN)
            //        && p.y()>=ROBOT_MARGIN && p.y()<=144-ROBOT_MARGIN;
            boolean clearance =
                    p.x() >= ROBOT_MARGIN
                            && p.x() <= 144 - ROBOT_MARGIN
                            && p.y() >= ROBOT_MARGIN
                            && p.y() <= 144 - ROBOT_MARGIN;
            front=clearance && -dy*target.facingY>0;
            reachable=front && angle>=Turret.MIN_ANGLE_DEG && angle<=Turret.MAX_ANGLE_DEG;
            if (reachable) turret.setTargetAngle(angle);
        }
        if (gamepad1.bWasPressed()) stopShot();
        else if (gamepad1.yWasPressed() && state==State.IDLE) {
            if (armed) stopShot();
            else if (localized) {
                armed=true; inBand=false;
            }
        }
        if (armed) flywheel.setVelocity(velocity);
        double actual=flywheel.getVelocity();
        boolean aligned=localized && reachable && sticksStill && still.seconds()>=.35 && turret.isAtTarget() && Math.abs(turret.getAngularVelocityDegPerSec())<5;
        if (!aligned || !armed || !Double.isFinite(actual) || Math.abs(actual-velocity)>VELOCITY_TOL) inBand=false;
        else if (!inBand) {inBand=true; stable.reset();}
        ready=FIELD_VERIFIED && inBand && stable.seconds()>=.2;
        if (ready){
            blocker.open();stage.reset(); state=State.FEEDING;
            transfer.setPower(1);
            flywheel.setVelocity(velocity);
            shotDistance = distance;
            shotVelocity = velocity;
            shotActual = actual;
            shotAngle = angle;
            shotTarget = target;
            shotIncidence = incidence;
        }
        if (state!=State.IDLE && (!aligned || !armed))
            stopShot();
        //if (gamepad1.aWasPressed() && state==State.IDLE && ready && !pendingResult) {
        //    blocker.open(); stage.reset(); state=State.OPENING;
        //    shotX=p.x(); shotY=p.y(); shotHeading=Math.toDegrees(p.heading());
        //}
       // if (state==State.OPENING) {
       //     if (!ready) stopShot();
       //     else if (blocker.isReady() && stage.seconds()>=Blocker.SETTLE_SECONDS) {
       //         shotDistance=distance; shotVelocity=velocity; shotActual=actual; shotAngle=angle;
       //         shotTarget=target; shotIncidence=incidence;
        //        shotX=p.x(); shotY=p.y(); shotHeading=Math.toDegrees(p.heading());
        //        transfer.setPower(1); stage.reset(); state=State.FEEDING;
          //  }
        else if (state==State.FEEDING && stage.seconds()>=FEED_SECONDS) {
            transfer.stop(); blocker.close(); state=State.IDLE;
            pendingResult=true; shotNumber++;
        }
        if (pendingResult && (gamepad1.dpadLeftWasPressed() || gamepad1.dpadRightWasPressed())) {
            String result=gamepad1.dpadRightWasPressed()?"HIT":"MISS";
            logResult(result);
            pendingResult=false;
        }
        telemetry.addData("Pose",finite?String.format("%.1f %.1f %.1f deg",p.x(),p.y(),Math.toDegrees(p.heading())):"INVALID");
        telemetry.addData("Localized / field verified",localized+" / "+FIELD_VERIFIED);
        telemetry.addData("Alliance / cell",(blue?"BLUE":"RED")+" / "+target);
        telemetry.addData("Reset mark",blue?"136, 9.5,270 deg":"7.25,134.5, 90 deg");
        telemetry.addData("Incidence deg",incidence);
        telemetry.addData("Front / reachable",front+" / "+reachable);
        telemetry.addData("Distance / turret", "%.2f in / %.2f deg",distance,angle);
        telemetry.addData("Turret target", "%.2f deg", angle);
        telemetry.addData("Turret actual", "%.2f deg",
                turret.getAngleDegrees());
        telemetry.addData("Velocity target / actual","%.0f / %.0f",velocity,actual);
        telemetry.addData("Aligned / ready",aligned+" / "+ready);
        telemetry.addData("Armed / state",armed+" / "+state);
        telemetry.addData("Record",pendingResult?"Dpad RIGHT hit / LEFT miss":"A test shot; Y spin; B stop");
        telemetry.update();
    }
    private void logResult(String result) {
        Log.i("AIM_CAL",String.format(java.util.Locale.US,"%d,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%s",shotNumber,shotTarget.name(),shotX,shotY,shotHeading,shotDistance,shotAngle,shotIncidence,shotVelocity,shotActual,result));
    }
    private void stopShot() {
        if (state==State.FEEDING) {
            shotNumber++; logResult("ABORTED");
        }
        transfer.stop(); blocker.close();
        flywheel.stop(); armed=false; inBand=false; state=State.IDLE;
    }
    private static double dz(double v) {return Math.abs(v)<.05?0:v;}
    private static double wrap(double a) {return Math.atan2(Math.sin(a),Math.cos(a));}
    @Override public void onStop() {if(follower!=null){follower.stop();follower.update();} stopShot(); turret.stop();}
}
