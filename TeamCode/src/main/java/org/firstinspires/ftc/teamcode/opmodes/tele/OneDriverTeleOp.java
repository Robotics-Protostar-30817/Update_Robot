package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.*;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

@TeleOp(name = "Simple Pedro TeleOp", group = "TeleOp")
public class OneDriverTeleOp extends NextFTCOpMode {
    private static final double DEADZONE = 0.05;
    private static final double DRIVE_SCALE = 0.6;
    private static final double SHOT_VELOCITY = 1100;
    private static final double VELOCITY_TOLERANCE = 25;
    private static final double STABLE_SECONDS = 0.2;
    private static final double SHOT_TIMEOUT = 6.0;
    private static final double INTAKE_POWER = 1.0;
    private final double Default_P=10;
    private final double Default_I =3;
    private final double Default_D =0;
    private final double Default_F=11.7;
    private final Flywheel flywheel = Flywheel.INSTANCE;
    private final Transfer transfer = Transfer.INSTANCE;
    private final Blocker blocker = Blocker.INSTANCE;
    private final IntakeRamp ramp = IntakeRamp.INSTANCE;
    private final Turret turret = Turret.INSTANCE;
    private Follower follower;
    private enum Mode { IDLE, LOWERING, INTAKE, SPIN_UP, OPENING, SHOOTING }
    private Mode mode = Mode.IDLE;
    private final ElapsedTime stage = new ElapsedTime();
    //private final ElapsedTime shot = new ElapsedTime();
    private final ElapsedTime stable = new ElapsedTime();
    private boolean inBand;
    private boolean initialized;

    private boolean transfer_active=false;
    public OneDriverTeleOp() {
        addComponents(new SubsystemComponent(flywheel, transfer, blocker, ramp, turret));
    }

    /*
    public void handleInitialPose(){

        //save directly from auto
        Pose savedPose = robot.getAutonomousEndPose();

        if (savedPose != null) {
            follower.setPose(savedPose);
        }

        //use predefined parkPose
        follower.setPose(?);

        //reset the position of the robot at a certain pos
        //The reset should only be allowed while the robot is stationary and not shooting.
        private final Pose resetPose =
                PoseFactory.degrees().of(12, 12, 0);
    }

    */

    @Override public void onInit() {
        follower = Constants.create(hardwareMap);

        flywheel.init(hardwareMap.get(DcMotorEx.class, "flywheel"));
        flywheel.setCoefficients(new PIDFCoefficients(Default_P,Default_I,Default_D,Default_F));
        transfer.init(hardwareMap.get(DcMotorEx.class, "transfer1"),
                hardwareMap.get(DcMotorEx.class, "transfer2"));
        blocker.init(hardwareMap.get(Servo.class, "blocker"));
        ramp.init(hardwareMap.get(Servo.class, "ramp"));
        turret.init(hardwareMap.get(DcMotorEx.class, "turret"));
        initialized = true;
        stopMechanisms();
        turret.setTargetAngle(0);
        telemetry.addLine("Align turret forward before INIT. A shoot | Y intake | B stop");
        telemetry.update();
    }

    @Override public void onUpdate() {
        double forward = deadzone(-gamepad1.left_stick_y) * DRIVE_SCALE;
        double lateral = deadzone(-gamepad1.left_stick_x) * DRIVE_SCALE;
        double turn = deadzone(-gamepad1.right_stick_x) * DRIVE_SCALE;
        follower.manual(forward, lateral, turn);
        follower.update();

        if (gamepad1.bWasPressed()) {
            stopMechanisms();
        }else if (gamepad1.right_bumper){
            if (ramp.isLowered()){
                ramp.raise();
            }else ramp.lower();
        }
        else if (gamepad1.aWasPressed()) {
            boolean wasShooting = isShooting();
            stopMechanisms();
            if (!wasShooting) {
                flywheel.setVelocity(SHOT_VELOCITY);
                //shot.reset();
                inBand = false;
                mode = Mode.SPIN_UP;
            }
        } else if (gamepad1.yWasPressed()) {
            //boolean wasIntaking = mode == Mode.INTAKE;
            if (transfer_active) {
                transfer.stop();
            }else {
                //ramp.lower();
                transfer.setPower(INTAKE_POWER);
                //stage.reset();
                //mode = Mode.LOWERING;
            }
        }
        updateMechanisms();
        Pose pose = follower.pose();
        telemetry.addData("Mode", mode);
        telemetry.addData("Flywheel ticks/s", "%.0f", flywheel.getVelocity());
        telemetry.addData("Pose", "%.1f, %.1f, %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    private void updateMechanisms() {
        switch (mode) {
            //case LOWERING:
            //    if (ramp.isLowered()) {
            //        transfer.setPower(INTAKE_POWER);
            //        mode = Mode.INTAKE;
            //    }
             //   break;
            case SPIN_UP:
                double actual = flywheel.getVelocity();
                if (!Double.isFinite(actual) || Math.abs(actual - SHOT_VELOCITY) > VELOCITY_TOLERANCE) {
                    inBand = false;
                } else {
                    if (!inBand) { stable.reset(); inBand = true; }
                    if (stable.seconds() >= STABLE_SECONDS) {
                        blocker.open();
                        stage.reset();
                        mode = Mode.OPENING;
                    }
                }
                break;
            case OPENING:
                if (blocker.isReady()) {
                    transfer.setPower(1.0);
                    mode = Mode.SHOOTING;
                }
                break;
            default: break;
        }
    }

    private boolean isShooting() {
        return mode == Mode.SPIN_UP || mode == Mode.OPENING || mode == Mode.SHOOTING;
    }

    private void stopMechanisms() {
        transfer.stop();
        blocker.close();
        flywheel.stop();
        ramp.raise();
        mode = Mode.IDLE;
        inBand = false;
    }

    private static double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }

    @Override public void onStop() {
        if (follower != null) { follower.stop(); follower.update(); }
        if (initialized) { stopMechanisms(); turret.stop(); }
    }

    public double calculateTurretAngle(
            Pose robotPose,
            double targetX,
            double targetY) {

        double dx = targetX - robotPose.x();
        double dy = targetY - robotPose.y();

        double targetHeading = Math.atan2(dy, dx);

        double error = targetHeading - robotPose.heading();

        return Math.toDegrees(
                Math.atan2(Math.sin(error), Math.cos(error))
        );
    }
}
