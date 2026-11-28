package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.DriveDiagnostics;
import org.firstinspires.ftc.teamcode.pedro.auto.PathUtility;
import org.firstinspires.ftc.teamcode.pedro.auto.RedScoringPaths;
import org.firstinspires.ftc.teamcode.subsystems.CompleteShooter;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.CommandManager;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.commands.utility.LambdaCommand;
import dev.nextftc.core.commands.utility.NullCommand;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * NextFTC command-based Red Scoring Autonomous using fixed shooting pose and RPM.
 * Keeps AutoAim disabled; checks Vision for Red Scoring scorablity, spins flywheel
 * from 800 RPM standby to SHOT_FLYWHEEL_RPM, opens blocker, and feeds POLLEN.
 */
@Autonomous(name = "RedScoring - NextFTC testing Navigation Only", group = "Autonomous")
public class RedScoringNextFTCAuto_NavigationOnly  extends NextFTCOpMode {

    private static final String LOG_TAG = "RedScoringNextFTCNavigation";

    private static final Vision.Cell.Color TARGET_COLOR = Vision.Cell.Color.RED;

    private static final Vision.Cell.Location TARGET_LOCATION = Vision.Cell.Location.SCORING;
    private static final double AUTO_SECONDS = 30.0;
    private boolean autoTerminated = false;
    private static final double PARK_RESERVE_SECONDS = 3.5;

    // Fixed shooting constants for scoringPose (tune after testing)
    private static final double SHOT_FLYWHEEL_RPM = 2800.0;
    private static final double IDLE_FLYWHEEL_RPM = CompleteShooter.IDLE_FLYWHEEL_RPM; // 800.0
    private static final double HOOD_SHOT_POSITION = 0.50;
    private static final double FEED_DURATION_SECONDS = 1.6;
    private static final double COLLECT_SETTLE_SECONDS = 2.0;

    private static final double CELL_SCORABLE_SECONDS = 5.0;
    //private final Robot robot = Robot.INSTANCE;

    private final Vision vision = Vision.INSTANCE;

    private Follower follower;
    private RedScoringPaths paths;
    private AutoCommands autoCommands;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean emergencyParkTriggered = false;
    private boolean normalParkingStarted = false;
    private boolean flywheelSpinningForShot = false;
    private String phaseStatus = "Initialized";

    private final ElapsedTime logTimer = new ElapsedTime();

    private DriveDiagnostics driveDiagnostics;

    public RedScoringNextFTCAuto_NavigationOnly() {
      //  addComponents(new SubsystemComponent(robot.shooterAndVisionSubsystems()));
        addComponents(new SubsystemComponent(vision));
    }

    @Override
    public void onInit() {
        follower = Constants.create(hardwareMap);
        paths = new RedScoringPaths();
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
        vision.init(hardwareMap, telemetry);
        /*
        robot.initShooterAndVision(
                hardwareMap,
                telemetry,
                Vision.Cell.Color.RED,
                Vision.Cell.Location.SCORING,
                true
        );

        // Lock turret at center and set fixed hood angle for scoringPose
        robot.turret.setTargetAngle(0.0);
        robot.hood.setPosition(HOOD_SHOT_POSITION);
        flywheelSpinningForShot = false;
        */
        autoCommands = new AutoCommands(follower, vision, driveDiagnostics, autoTimer, () -> phaseStatus,
                status -> phaseStatus = status
        );
        telemetry.addLine("Red Scoring NextFTC Navigation Only  (Fixed Pose Mode)");
        telemetry.update();
    }


    @Override
    public void onStartButtonPressed() {
        autoTimer.reset();
        logTimer.reset();
        emergencyParkTriggered = false;
        normalParkingStarted = false;
        autoTerminated = false;

        driveDiagnostics.log(autoTimer.seconds(), phaseStatus, "Auto Started", follower);


        new SequentialGroup(
                // 1. Approach scoringPose while pre-spinning flywheel to SHOT_FLYWHEEL_RPM
                autoCommands.phaseCommand("1. Approach + Spin Up"),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.initialApproach),
                        new NullCommand()//spinUpFlywheelCommand()//idle speed
                ),
                autoCommands.phaseCommand("1.5, wait for scoring cell to be scorable"),

                autoCommands.waitForScoringThenShootCommand(TARGET_COLOR, TARGET_LOCATION,FEED_DURATION_SECONDS,
                        "First Shooting with Preload", new Delay(FEED_DURATION_SECONDS)),

                // 2. Drive to Flower & collect in parallel (drop flywheel to 800 RPM standby)
                autoCommands.phaseCommand("2. Drive & Collect Flower"),
                    //   idleFlywheelCommand(),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.driveToFlower),
                        new NullCommand() //   robot.completeShooter.startCollectingCommand()
                ),
                new Delay(COLLECT_SETTLE_SECONDS),

                // 3. Return to scoringPose & pre-spin flywheel during transit
                autoCommands.phaseCommand("3. Return + Spin Up"),
                new ParallelGroup(
                        autoCommands.followPathCommand(paths.flowerToScoring),
                        new NullCommand()
                      //  new SequentialGroup(
                     //           new Delay(0.5),
                       //         robot.completeShooter.stopCollectingCommand(),
                       //         spinUpFlywheelCommand()
                      //  )
                ),

                //waitForScoringThenShootCommand("Second Shoot after collecting Flower Pollen"),
                autoCommands.waitForScoringThenShootCommand(TARGET_COLOR, TARGET_LOCATION,FEED_DURATION_SECONDS,
                        "Second Shoot after collecting Flower Pollen", new Delay(FEED_DURATION_SECONDS)),
                // 4. Park
                new InstantCommand(() -> {
                    phaseStatus = "4. Parking";
                    normalParkingStarted = true;
                }),
              //  idleFlywheelCommand(),
                //stopFlywheelCommand(),
                autoCommands.followPathCommand(paths.scoringToPark),
                new InstantCommand(() -> {
                    phaseStatus = "Finished";
                    follower.stop();
                })
        ).schedule();
    }

   // @Override
   // public void onStartButtonPressed() {
   //     autoTimer.reset();
   //     phaseStatus = "STARTED - NO MOVEMENT";
   // }
/*
    @Override
    public void onUpdate() {
        follower.update();

        telemetry.addData("Status", phaseStatus);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );
        telemetry.update();
    }
    */
    @Override
    public void onUpdate() {
        if (autoTerminated) {
            return;
        }

        if (autoTimer.seconds() >= AUTO_SECONDS) {
            autoTerminated = true;
            CommandManager.INSTANCE.cancelAll();
            follower.stop();
            driveDiagnostics.stopAllMotors();
            phaseStatus = "AUTO TIME LIMIT";
            telemetry.addData("Phase", phaseStatus);
            telemetry.update();
            return;
        }

        follower.update();

        // Periodic logging every 0.10s (matching RedScoringAuto)
        if (logTimer.seconds() >= 0.10) {
            driveDiagnostics.log(autoTimer.seconds(), phaseStatus, "Periodic", follower);
            logTimer.reset();
        }


        // Keep commanding target RPM while shooting/spinning up so CompleteShooter's
        // 800 RPM idle loop does not override it
       // if (flywheelSpinningForShot) {
       //     robot.flywheel.setFlywheelRPM(SHOT_FLYWHEEL_RPM);
       // }

        if (!emergencyParkTriggered && !normalParkingStarted  &&
                autoTimer.seconds() >= AUTO_SECONDS - PARK_RESERVE_SECONDS) {
            emergencyParkTriggered = true;
           // flywheelSpinningForShot = false;
            phaseStatus = "EMERGENCY PARK";
            PathUtility.warning(LOG_TAG, "Triggering emergency park at t=" + autoTimer.seconds());
            driveDiagnostics.log(autoTimer.seconds(), phaseStatus, "Emergency Park Triggered", follower);

            CommandManager.INSTANCE.cancelAll();
          //  robot.transfer.stopFeed();
          //  robot.blocker.close();
          //  robot.completeShooter.stopCollecting();

            Pose current = follower.pose();
            if (current != null) {
                //followPathCommand(paths.emergencyPark(current)).schedule();
                new SequentialGroup(
                        autoCommands.followPathCommand(paths.emergencyPark(current)),
                        new InstantCommand(() -> {phaseStatus = "Emergency Park Finished";
                            follower.stop();
                        })
                ).schedule();
            }
        }

        telemetry.addData("Phase", phaseStatus);
        telemetry.addData("Time", "%.2f / %.0f s", autoTimer.seconds(), AUTO_SECONDS);
        telemetry.addData("Pose", PathUtility.formatPose(follower.pose()));
        telemetry.addData("Scoring Scorable", vision.isRedScoringScorable());
       // telemetry.addData("Flywheel Target / Actual RPM", "%.0f / %.0f",
      //          flywheelSpinningForShot ? SHOT_FLYWHEEL_RPM : IDLE_FLYWHEEL_RPM,
      //          robot.flywheel.getFlywheelRPM());
      //  telemetry.addData("Flywheel Ready", robot.flywheel.isReadyToShoot());
        telemetry.addData("Follower Busy", follower.isBusy());
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Remaining Time", "%.2f s", Math.max(0, AUTO_SECONDS - autoTimer.seconds()));
        telemetry.update();
    }

    @Override
    public void onStop() {
      //  flywheelSpinningForShot = false;
      //  robot.completeShooter.stop();
        if (follower != null) follower.stop();
        if (driveDiagnostics != null) {
            driveDiagnostics.log(autoTimer.seconds(), phaseStatus, "Auto Stopped", follower);
            driveDiagnostics.stopAllMotors();
        }
        vision.close();
        PathUtility.info(LOG_TAG, "Auto stopped, camera closed, drivetrain stopped.");

        //  robot.vision.close();
    }

}