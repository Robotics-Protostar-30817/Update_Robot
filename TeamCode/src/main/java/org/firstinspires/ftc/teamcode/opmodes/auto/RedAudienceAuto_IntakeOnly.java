package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static org.firstinspires.ftc.teamcode.utility.ShootingConfig.autoShooting;
import static org.firstinspires.ftc.teamcode.utility.ShootingConfig.close_autoShooting;
import static org.firstinspires.ftc.teamcode.utility.ShootingConfig.autoShooting_1075;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.DriveDiagnostics;
import org.firstinspires.ftc.teamcode.pedro.auto.PathUtility;
import org.firstinspires.ftc.teamcode.pedro.auto.RedAudiencePaths;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.utility.FlywheelConfig;
import org.firstinspires.ftc.teamcode.utility.ShootingConfig;

import dev.nextftc.core.commands.CommandManager;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * NextFTC command-based Red Audience Autonomous using fixed shooting pose and RPM.
 * Keeps AutoAim disabled; checks Vision for Red Audience scorability, spins flywheel
 * from 800 RPM standby to SHOT_FLYWHEEL_RPM, opens blocker, and feeds POLLEN.
 */
@Autonomous(name = "RedAud_Full - Intake and close Shot ", group = "Autonomous")
public class RedAudienceAuto_IntakeOnly extends NextFTCOpMode {

    private static final String LOG_TAG = "RedAud_Short_NextNO";
    private static final Vision.Cell.Color TARGET_COLOR = Vision.Cell.Color.RED;

    private static final Vision.Cell.Location TARGET_LOCATION = Vision.Cell.Location.AUDIENCE;
    private boolean autoTerminated = false;
    //private static final double AUTO_SECONDS = 30.0;
    private static final double PARK_RESERVE_SECONDS = 3;

    // Fixed shooting constants for shootPose (tune after testing)
    //private static final double SHOT_Velocity = autoShooting.targetVelocity;//tune robot
    private static final double IDLE_FLYWHEEL_Velocity = FlywheelConfig.IDLE_VELOCITY;// 800.0
    //private static final double HOOD_SHOT_POSITION = 0.50; //tune robot
    //private static final double FEED_DURATION_SECONDS = 1.6;
    //private static final double COLLECT_SETTLE_SECONDS = 1.5;

    private final Robot robot = Robot.INSTANCE;

    private Follower follower;
    private RedAudiencePaths paths;
    private AutoCommands autoCommands;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();
    private boolean emergencyParkTriggered = false;
    private boolean normalParkStarted =false;
    private DriveDiagnostics driveDiagnostics;
    private boolean flywheelSpinningForShot = true;
    private String phaseStatus = "Initialized";


    public RedAudienceAuto_IntakeOnly() {
        addComponents(new SubsystemComponent(robot.shooterAndVisionSubsystems()));
        //addComponents(new SubsystemComponent(vision));
    }
    @Override
    public void onInit() {
        // Invalidate any previous run before starting this Autonomous.
        robot.clearAutonomousEndPose();
        follower = Constants.create(hardwareMap);
        paths = new RedAudiencePaths();
        follower.setPose(paths.startPose);
        follower.update();

        // Matches Constants.drivetrainConfig motor names without touching motor settings
        driveDiagnostics = new DriveDiagnostics(
                hardwareMap,
                "leftFront",
                "rightFront",
                "leftBack",
                "rightBack",
                LOG_TAG
        );

        robot.initShooterAndVision(hardwareMap,
                telemetry, //TARGET_COLOR, TARGET_LOCATION,
                true
        );

        // Lock turret at center and set fixed hood angle for shootPose
        robot.turret.disableRotation();
        //robot.hood.setPosition(HOOD_SHOT_POSITION);
        flywheelSpinningForShot = false;
        autoCommands = new AutoCommands( follower, //driveDiagnostics,
                autoTimer,
                () -> phaseStatus,
                value -> phaseStatus = value
        );

        telemetry.addLine("Red Audience Auto Ready v=1075");
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        autoTimer.reset();
        logTimer.reset();
        emergencyParkTriggered = false;
        normalParkStarted = false;
        autoTerminated = false;

        driveDiagnostics.log(autoTimer.seconds(), phaseStatus, "Auto RA Started", follower);

        new SequentialGroup(
                // 1. Approach shootPose while pre-spinning flywheel to SHOT_FLYWHEEL_RPM
                autoCommands.phaseCommand("1. Approach + Spin Up"),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.initialApproach,PathUtility.PATH_MIN_TIME)
                        //,
                       // autoCommands.idleFlywheelCommand(robot, FlywheelConfig.IDLE_VELOCITY,"Warm Up Flywheel")
                ),
                //2. Shot directly since RedAudience Cell is available.
                autoCommands.phaseCommand("2. Shot Pre-load"),
                /*
                autoCommands.shootContinuousCommandAuto(robot, "First shoot",
                        //close_autoShooting,//
                        autoShooting_1075,
                        val->flywheelSpinningForShot=val),
                // 3. Drive to Flower & collect
                */
                 autoCommands.delayCommand(5),
                autoCommands.phaseCommand("3. Drive & Collect Flower"),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.driveToFlower,PathUtility.PATH_MIN_TIME),
                        autoCommands.lowerRampCommand(robot,"Lower the intakeRamp also")
                ),
               // new ParallelGroup(
                 //       autoCommands.manualDriveCommand(
                   //             "Push Toward Flower",
                     //           0.30, 0.0, 0.0, PathUtility.COLLECT_MAX_TIME),
                      //  autoCommands.intakeCommand(robot, "Collect Pollens", 1.0,
                       //         PathUtility.COLLECT_MAX_TIME)
                //),
                autoCommands.pushIntakeCommand(robot,0.3,0.2,1),
                /*
                new ParallelGroup(
                        new SequentialGroup(
                                autoCommands.manualDriveCommand(
                                        "Forward and Left",
                                        0.30, 0.2, 0, 1),

                                autoCommands.manualDriveCommand(
                                        "Forward and Right",
                                        0.30, -0.2, 0, 1)
                        ),

                        autoCommands.intakeCommand(
                                robot, "Collect Pollens", 1.0, 2)
                ),*/
                //autoCommands.raiseRampCommand(robot, "finish intake"),

                // 4. Return to Audience shootPose & pre-spin flywheel during transit
                autoCommands.phaseCommand("4. Return + Spin Up"),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.flowerToAudience,PathUtility.PATH_MIN_TIME),
                        autoCommands.idleFlywheelCommand(robot, FlywheelConfig.IDLE_VELOCITY,"Warm Up Flywheel"),
                        autoCommands.raiseRampCommand(robot, "finish intake")
                ),
                autoCommands.phaseCommand("5. Check and Shoot"),
                autoCommands.waitForScoringThenShootCommand(robot.vision,
                        TARGET_COLOR,TARGET_LOCATION, "Second RED_Aud Shoot",
                        autoCommands.shootContinuousCommandAuto(robot, "Second shoot",
                                close_autoShooting,// autoShooting,
                                val->flywheelSpinningForShot=val)
                ),
                /*
                // 6. Drive to Garden & collect (drop flywheel back to 800 RPM standby)
                autoCommands.phaseCommand("2. Drive and Collect Garden"),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.driveToGarden,PathUtility.PATH_MIN_TIME)
                        //       robot.completeShooter.startCollectingCommand()
                ),
                //autoCommands.delayCommand(PathUtility.COLLECT_MAX_TIME),

                // 7. Return to Audience shootPose & pre-spin flywheel during transit
                autoCommands.phaseCommand("3. Return + Spin Up"),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.gardenToAudience,PathUtility.PATH_MIN_TIME),
                        autoCommands.idleFlywheelCommand(robot, FlywheelConfig.IDLE_VELOCITY,"Warm Up Flywheel")
                ),
               autoCommands.waitForScoringThenShootCommand(robot.vision,
                               TARGET_COLOR,TARGET_LOCATION, "Third RED_Aud Shoot",
                     autoCommands.shootContinuousCommandAuto(robot, "Third shoot",
                          autoShooting_1075,// autoShooting,
                         val->flywheelSpinningForShot=val)
                ),
                */

                // 6. Park
                autoCommands.phaseCommand("6. Parking"),
                new InstantCommand(() -> {
                    phaseStatus = "6. Parking";
                    normalParkStarted = true;
                }),
                autoCommands.followPathCommand(paths.driveToPark,PathUtility.PATH_MIN_TIME),
                //new InstantCommand(() -> { follower.stop(); phaseStatus = "Finished";})
                new InstantCommand(() -> {
                    follower.stop();
                    stopShootingHardware();
                    phaseStatus = "Finished";
                })
        ).schedule();
    }

    @Override
    public void onUpdate() {
        if (autoTerminated) {
            return;
        }
        if (autoTimer.seconds() >= PathUtility.AUTO_SECONDS) {
            autoTerminated = true;
            CommandManager.INSTANCE.cancelAll();
            robot.saveAutonomousEndPose(follower.pose());
            follower.stop();
            stopShootingHardware();
            robot.vision.close();
            driveDiagnostics.stopAllMotors();
            phaseStatus = "Autonomous Time Expired";
            telemetry.addData("Phase", phaseStatus);
            telemetry.update();
            return;
        }

        follower.update();

        // Emergency park watchdog before 30s expiration
        if (!emergencyParkTriggered && (!normalParkStarted || !follower.isBusy())
                && autoTimer.seconds() > PathUtility.AUTO_SECONDS - PARK_RESERVE_SECONDS) {
            emergencyParkTriggered = true;
            //  flywheelSpinningForShot = false;
            phaseStatus = "EMERGENCY PARK";
            PathUtility.warning(LOG_TAG, "Triggering emergency park at t=" + autoTimer.seconds());
            CommandManager.INSTANCE.cancelAll();
            follower.stop();
            stopShootingHardware();
            //robot.completeShooter.stopCollecting();

            Pose current = follower.pose();
            if (current != null) {
                new SequentialGroup(
                        autoCommands.followPathCommand(paths.emergencyPark(current),
                                PathUtility.PATH_MIN_TIME),
                        new InstantCommand(() -> {
                            robot.saveAutonomousEndPose(follower.pose());
                            follower.stop();
                            phaseStatus = "Emergency Parking Finished";
                        })
                ).schedule();
                //robot.saveAutonomousEndPose(follower.pose());
            } else {
                phaseStatus = "Emergency Parking - Invalid Pose";
                driveDiagnostics.stopAllMotors();
            }
        }

        telemetry.addData("Phase", phaseStatus);
        telemetry.addData("Time", "%.2f / %.0f s", autoTimer.seconds(), PathUtility.AUTO_SECONDS);
        telemetry.addData("Pose", PathUtility.formatPose(follower.pose()));
        telemetry.addData("Audience Scorable", robot.vision.isRedAudienceScorable());
        telemetry.addData("Flywheel Shooting", flywheelSpinningForShot);
        telemetry.addData("Shot Target Velocity", close_autoShooting.targetVelocity);
        telemetry.addData("Actual Velocity", robot.flywheel.getVelocity());
        telemetry.addData("Blocker Open", robot.blocker.isOpen());
        telemetry.addData("Follower Busy", follower.isBusy());
        telemetry.addData("Emergency Park", emergencyParkTriggered);

        telemetry.update();
    }


    @Override
    public void onStop() {
        autoTerminated = true;
        robot.saveAutonomousEndPose(follower.pose());
        CommandManager.INSTANCE.cancelAll();
        if (follower != null) {
            follower.stop();
        }
        stopShootingHardware();
        if (driveDiagnostics != null) {
            driveDiagnostics.stopAllMotors();
        }
        robot.vision.close();
    }
    private void stopShootingHardware() {
        flywheelSpinningForShot = false;
        robot.turret.stop();
        robot.transfer.stop();
        robot.blocker.close();
        robot.flywheel.stop();
        robot.intakeRamp.stop();
    }
}