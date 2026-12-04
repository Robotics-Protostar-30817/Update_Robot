package org.firstinspires.ftc.teamcode.opmodes.telegame;


import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.camera.delegating.DelegatingCaptureSequence;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.*;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.auto.*;
import org.firstinspires.ftc.teamcode.utility.LocalizationShotTable;
public abstract class TwoDriversTeleOpNew extends NextFTCOpMode {
    protected abstract boolean blue();

    public final static Pose red_corner =PoseFactory.degrees().of(7.25,134.5, 90);
    public final static Pose blue_corner = PoseFactory.degrees().of(136, 9.5,270);

    private final Flywheel flywheel=Flywheel.INSTANCE;
    private final Transfer transfer=Transfer.INSTANCE;
    private final Blocker blocker=Blocker.INSTANCE;
    private final IntakeRamp ramp=IntakeRamp.INSTANCE;
    private final Turret turret=Turret.INSTANCE;
    private Follower follower;

    private static final double driveTrain_power =0.7;
    private static final double driveTrain_slow_power=0.5;
    private Pose previous;
    private boolean localized, initialized, corner, inhibited, inBand, wasReady, collecting;
    private static final double IDLE_VELOCITY=850, MANUAL_VELOCITY=1100;
    private boolean manualMode, recovery, releaseRequired=true;
    private boolean movedBeforeLocalization;
    private Pose setupPrevious;
    private final ElapsedTime setupStill = new ElapsedTime();
    private double correction=0;
    private final ElapsedTime trimClock=new ElapsedTime();
    private static final double TRIM_RATE=10, MAX_TRIM=10;
    private double commanded=0, latched;
    private int intakeDirection=0;
    private static final double REVERSE_INTAKE_POWER=-1.0;
    private CellTarget last=CellTarget.NONE;
    private final ElapsedTime still=new ElapsedTime(), stable=new ElapsedTime(), stage=new ElapsedTime(), shot=new ElapsedTime();
    private enum Mode { IDLE, OPENING, SHOOTING }
    private Mode mode=Mode.IDLE;
    private String status="Select pose source, then X";
    public TwoDriversTeleOpNew(){
        addComponents(new SubsystemComponent(flywheel,transfer,blocker,ramp,turret));
    }

    @Override public void onInit(){
        follower=Constants.create(hardwareMap);
        flywheel.init(hardwareMap.get(DcMotorEx.class,"flywheel"));
        flywheel.setCoefficients(new PIDFCoefficients(10,3,0,11.7));
        transfer.init(hardwareMap.get(DcMotorEx.class,"transfer1"),
                hardwareMap.get(DcMotorEx.class,"transfer2"));
        blocker.init(hardwareMap.get(Servo.class,"blocker"));
        ramp.init(hardwareMap.get(Servo.class,"ramp"));
        turret.init(hardwareMap.get(DcMotorEx.class,"turret"));
        initialized=true;
        stopAll();
        turret.setTargetAngle(0);
        telemetry.addLine("Align turret before INIT. ");
        telemetry.addLine("After START: Dpad_Up + Dpad_Left for good same-alliance Auto park;");
        telemetry.addLine("otherwise drive to field corner and Dpad_left");
        telemetry.update();
    }

    @Override public void onUpdate(){
        double f=dz(-gamepad1.left_stick_y), l=dz(-gamepad1.left_stick_x), r=dz(-gamepad1.right_stick_x);
        boolean centered=f==0 && l==0 && r==0;

        double driveScale = localized ? driveTrain_power : driveTrain_slow_power;
        follower.manual(f*driveScale,l*driveScale,r*driveScale); follower.update();

        Pose p=follower.pose();
        // Hold LB + dpad_left at rest to enter recovery; release before confirming.
        if(localized && centered && gamepad1.left_bumper && gamepad1.dpadLeftWasPressed()){
            stopAll(); releaseRequired=true; localized=false; recovery=true;
            corner=true;
            manualMode=false;
            inhibited=false; previous=null; last=CellTarget.NONE;
            movedBeforeLocalization=true; setupPrevious=p; setupStill.reset();
            status="Recovery: drive to corner, release Left_Bumper, press Dpad_left when stopped";
            telemetry.addData("Status",status); telemetry.update(); return;
        }
        if(!localized){
            // Any driving before confirmation invalidates the saved Auto pose.
            boolean poseMoved=finite(p) && finite(setupPrevious) &&
                    (Math.hypot(p.x()-setupPrevious.x(),p.y()-setupPrevious.y())>.05 ||
                            Math.abs(wrap(p.heading()-setupPrevious.heading()))>Math.toRadians(.3));
            if(!centered || poseMoved){movedBeforeLocalization=true; corner=true;}
            if(!centered || poseMoved || !finite(p) || setupPrevious==null) setupStill.reset();
            setupPrevious=p;
            if(!recovery && !movedBeforeLocalization && gamepad1.dpadUpWasPressed()) corner=false;//choose park pose
            if(gamepad1.dpadDownWasPressed()) corner=true;
            if(gamepad1.dpadLeftWasPressed()  && !gamepad1.left_bumper){
                if(!centered || setupStill.seconds()<.35 || !finite(p)) {
                    status="Stop robot, then press Dpad_Left again";
                } else {
                    //Pose candidate=corner?PoseFactory.degrees().of(blue()?136:7.25,blue()?9.5:134,blue()?90:270):
                    Pose candidate = corner?(blue()?blue_corner:red_corner):
                            (!movedBeforeLocalization && !recovery?Robot.INSTANCE.getAutonomousEndPose():null);
                    //if(finite(candidate) && candidate.x()>=0 && candidate.x()<=144 && candidate.y()>=0 && candidate.y()<=144 && (blue()?candidate.x()>72:candidate.x()<72)){
                    follower.setPose(candidate); follower.update();
                    localized=true; recovery=false; previous=null;
                    still.reset(); status="Pose set";
                    //}else {corner=true; status="No valid saved pose: drive to corner, then X";}
                }
            }
            telemetry.addData("Pose source",corner?"CORNER - RED 90 / BLUE 270":"SAVED AUTO - confirm good same-alliance normal park");
            telemetry.addData("Saved pose locked out",movedBeforeLocalization || recovery);
            telemetry.addData("Setup drive","Enabled at 50%; shooting disabled");
            telemetry.addData("Current heading",finite(p)?Math.toDegrees(p.heading()):Double.NaN);
            telemetry.addData("Status",status); telemetry.update(); return;
        }
        double dt=Math.min(.1,trimClock.seconds()); trimClock.reset();
        boolean autoRequest=gamepad1.a;
        boolean manualRequest=gamepad2.a && !autoRequest;
        boolean request=manualRequest || autoRequest;
        if(!request) releaseRequired=false;
        if(manualMode!=manualRequest){endFeed(); inBand=false; wasReady=false; manualMode=manualRequest;}
        double oldCorrection=correction;
        if(gamepad2.xWasPressed()) correction=0;
        else correction=Math.max(-MAX_TRIM,Math.min(MAX_TRIM,correction-dz(gamepad2.right_stick_x)*TRIM_RATE*dt));
        boolean trimming=Math.abs(correction-oldCorrection)>1e-6 || dz(gamepad2.right_stick_x)!=0;
        if(trimming){endFeed(); inBand=false; wasReady=false;}
        if(!centered || !finite(p) || !finite(previous) || Math.hypot(p.x()-previous.x(),p.y()-previous.y())>.05 || Math.abs(wrap(p.heading()-previous.heading()))>Math.toRadians(.3)) still.reset();
        previous=p;
        CellTarget target=finite(p)?(blue()?BlueShootingArea.selectTarget(p):RedShootingArea.selectTarget(p)):CellTarget.NONE;
        double distance=Double.NaN, angle=Double.NaN, velocity=Double.NaN;
        boolean reachable=false;
        if(target!=CellTarget.NONE){
            double h=p.heading(), dx=target.x-(p.x()-1.625*Math.cos(h)), dy=target.y-(p.y()-1.625*Math.sin(h));
            distance=Math.hypot(dx,dy); angle=Math.toDegrees(wrap(Math.atan2(dy,dx)-h))+correction;
            reachable =
                    p.x() >= 10.5
                            && p.x() <= 133.5
                            && p.y() >= 10.5
                            && p.y() <= 133.5
                            && -dy * target.facingY > 0
                            && angle >= Turret.MIN_ANGLE_DEG
                            && angle <= Turret.MAX_ANGLE_DEG;
            //reachable=p.x()>=(blue()?82.5:10.5) && p.x()<=(blue()?133.5:61.5) && p.y()>=10.5 && p.y()<=133.5 && -dy*target.facingY>0 && angle>=Turret.MIN_ANGLE_DEG && angle<=Turret.MAX_ANGLE_DEG;
            if(reachable) velocity=LocalizationShotTable.lookup(distance);
        }
        if (gamepad1.bWasPressed()) {
            if (ramp.isLowered())
                ramp.raise();
            else
                ramp.lower();
        }

        boolean reverseIntake=gamepad1.right_bumper;
        boolean intake=gamepad1.y || reverseIntake;
        boolean stop=gamepad2.b;
        if(stop){stopAll(); inhibited=true; releaseRequired=true; status="Stopped; G1 LB to resume";}
        else {
            if(gamepad1.leftBumperWasPressed() && !gamepad1.x) inhibited=false;
            if(!inhibited){
                if(manualMode) turret.setTargetAngle(0);
                else if(reachable) turret.setTargetAngle(angle);
            }
            if(manualMode) velocity=MANUAL_VELOCITY;
            boolean valid=(manualMode || reachable) && Double.isFinite(velocity) && velocity>0 && !inhibited;

            //if(!manualMode && target!=last){endFeed(); inBand=false; wasReady=false;}
            boolean targetChanged = target != last;

            if (targetChanged) {endFeed();inBand = false;wasReady = false;still.reset();}
            if (!inhibited) {
                if (manualMode) {turret.setTargetAngle(0);
                } else if (targetChanged) {
                    turret.setTargetAngle(0);
                } else if (reachable) {// Normal automatic aiming.
                    turret.setTargetAngle(angle);
                } else {// No target or target outside reachable range.
                    turret.setTargetAngle(0);
                }
            }

            if(intake && request) releaseRequired=true;
            boolean authorized=request && !releaseRequired && !intake && valid && !targetChanged;
            boolean aligned=authorized && !trimming && centered && finite(p) && still.seconds()>=.35 && turret.isAtTarget() && Math.abs(turret.getAngularVelocityDegPerSec())<5;
            if(mode!=Mode.IDLE && (!aligned || Math.abs(velocity-latched)>25)) endFeed();
            if(mode!=Mode.IDLE && shot.seconds()>=6){endFeed(); releaseRequired=true; authorized=false; aligned=false;}
            if(!authorized){endFeed(); setVelocity(inhibited?0:IDLE_VELOCITY);}
            else setVelocity(mode==Mode.IDLE?velocity:latched);
            if(intake && !inhibited && mode==Mode.IDLE){
                blocker.close();
                int direction=reverseIntake?-1:1;
                if(!collecting){//ramp.lower();
                    stage.reset(); collecting=true;}
                if(direction!=intakeDirection){transfer.stop(); intakeDirection=direction;}
                //if(ramp.isReady() && stage.seconds()>=IntakeRamp.SETTLE_SECONDS)
                transfer.setPower(direction<0?REVERSE_INTAKE_POWER:1.0);
            }else if(collecting){transfer.stop(); //ramp.raise();
                collecting=false; intakeDirection=0;}
            double actual=flywheel.getVelocity();
            if(!aligned || !Double.isFinite(actual) || Math.abs(actual-commanded)>25) inBand=false;
            else if(!inBand){inBand=true; stable.reset();}
            boolean ready=aligned && !collecting && inBand && stable.seconds()>=.2;
            if(mode==Mode.IDLE && ready){
                if(!wasReady){
                    if(manualMode) gamepad2.rumble(300);
                    else gamepad1.rumble(300);
                }
                latched=commanded;
                blocker.open();
                stage.reset(); shot.reset();
                mode=Mode.OPENING;
            }
            if(mode==Mode.OPENING){
                if(!ready) endFeed();
                else if(blocker.isReady() && stage.seconds()>=Blocker.SETTLE_SECONDS){
                    transfer.setPower(1); mode=Mode.SHOOTING;
                }
            }
            wasReady=ready;
            status=inhibited?"Aim inhibited":
                    reverseIntake?"Reverse intake":intake?"Intake":mode!=Mode.IDLE?mode.name():releaseRequired?"Release shooting buttons":authorized?"Spin up / align":valid?"Aiming - hold A to shoot":"Outside area or uncalibrated";

        }
        //added for correcting angle calculation
        telemetry.addData("Previous cell", last);
        telemetry.addData("Current cell", target);
        //telemetry.addData("Target changed", targetChanged);
        telemetry.addData("Calculated angle", angle);
        telemetry.addData("Commanded angle", turret.getTargetAngle());
        telemetry.addData("Actual angle", turret.getAngleDegrees());
        telemetry.addData("Reachable", reachable);

        last=target;
        telemetry.addData("Status",status); telemetry.addData("Aim mode",manualMode?"MANUAL - driver aims chassis":"AUTO"); telemetry.addData("Cell",target); telemetry.addData("Pose",finite(p)?String.format("%.1f %.1f %.1f",p.x(),p.y(),Math.toDegrees(p.heading())):"INVALID");
        telemetry.addData("Turret correction deg", "%.2f", correction); telemetry.addData("Distance / angle","%.2f / %.2f",distance,angle); telemetry.addData("Velocity target / actual","%.0f / %.0f",commanded,flywheel.getVelocity()); telemetry.addData("Blocker",blocker.isOpen()); telemetry.update();
    }
    private void setVelocity(double v){
        if(Math.abs(v-commanded)>.5 || (v==0 && commanded!=0)){
            if(v==0)
                flywheel.stop();
            else flywheel.setVelocity(v);
            commanded=v;
            inBand=false;
        }
    }
    private void endFeed(){if(mode!=Mode.IDLE){transfer.stop(); blocker.close(); mode=Mode.IDLE; inBand=false; wasReady=false;}}
    private void stopAll(){transfer.stop(); blocker.close(); ramp.raise(); flywheel.stop(); commanded=0; mode=Mode.IDLE; collecting=false; intakeDirection=0; inBand=false; wasReady=false;}
    private static boolean finite(Pose p){return p!=null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading());}
    private static double dz(double v){return Math.abs(v)<.05?0:v;}
    private static double wrap(double a){return Math.atan2(Math.sin(a),Math.cos(a));}
    @Override public void onStop(){if(follower!=null){follower.stop(); follower.update();} if(initialized){stopAll(); turret.stop();}}
}
