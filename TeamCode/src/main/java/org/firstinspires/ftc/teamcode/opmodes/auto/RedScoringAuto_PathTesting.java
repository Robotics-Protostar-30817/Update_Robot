package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.firstinspires.ftc.teamcode.utility.ShootingConfig.autoShooting_1075;
import static org.firstinspires.ftc.teamcode.utility.ShootingConfig.close_autoShooting;
import static org.firstinspires.ftc.teamcode.utility.ShootingConfig.autoShooting_low;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.DriveDiagnostics;
import org.firstinspires.ftc.teamcode.pedro.auto.PathUtility;
import org.firstinspires.ftc.teamcode.pedro.auto.RedScoringPaths;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.utility.LambdaCommand;
import dev.nextftc.core.commands.CommandManager;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;

/** Red Scoring autonomous with conditional second cycle. */
@Autonomous(name = "RedScor - Testing LowShooting", group = "Autonomous")
public class RedScoringAuto_PathTesting extends NextFTCOpMode {
    private static final String LOG_TAG = "RedScor_Conditional";
    private static final boolean PATH_ONLY = false;
    private static final double PARK_RESERVE_SECONDS = 2.0;
    private static final double SAFETY_MARGIN_SECONDS = 1.0;
    private static final double SHOOT_SECONDS = autoShooting_low.timeoutSeconds;
    private static final double COLLECT_SECONDS = PATH_ONLY ? 5.0 : PathUtility.COLLECT_MAX_TIME;
    // Estimated total travel + two turns; replace with measured worst-case time.
    private static final double FLOWER_TRAVEL_SECONDS = 9.0;
    private static final double SIMULATED_CELL_READY_AT = 15.0;
    //private static final double PARK_TOLERANCE_IN = 4.0;
    private boolean autoTerminated, parkFinished, firstVolleyCompleted;
    private String cycleDecision = "Pending";
    private final Robot robot = Robot.INSTANCE;
    private Follower follower;
    private RedScoringPaths paths;
    private AutoCommands autoCommands;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean emergencyParkTriggered = false;
    private boolean normalParkStarted =false;
    private DriveDiagnostics driveDiagnostics;
    private boolean flywheelSpinningForShot = true;
    private String phaseStatus = "Initialized";

    public RedScoringAuto_PathTesting() {
        addComponents(new SubsystemComponent(robot.shooterAndVisionSubsystems()));
    }

    @Override
    public void onInit() {
        // Invalidate any previous run before starting this Autonomous.
        robot.clearAutonomousEndPose();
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

        robot.initShooterAndVision(hardwareMap,
                telemetry, //TARGET_COLOR, TARGET_LOCATION,
                true
        );

        // Passive turret: align forward before INIT.
        robot.turret.disableRotation();
        flywheelSpinningForShot = false;
        autoCommands = new AutoCommands( follower,// driveDiagnostics,
                autoTimer,
                () -> phaseStatus,
                value -> phaseStatus = value
        );

        telemetry.addLine("Red Scoring Conditional Cycle");
        telemetry.update();
    }

    private double remainingTime() {
        return Math.max(0, PathUtility.AUTO_SECONDS - autoTimer.seconds());
    }

    private double secondCycleBudget() {
        return FLOWER_TRAVEL_SECONDS + COLLECT_SECONDS + SHOOT_SECONDS
                + PARK_RESERVE_SECONDS + SAFETY_MARGIN_SECONDS;
    }

    private boolean canStartShot() {
        return remainingTime() >= SHOOT_SECONDS + PARK_RESERVE_SECONDS + SAFETY_MARGIN_SECONDS;
    }

    private boolean cellReady() {
        return PATH_ONLY ? autoTimer.seconds() >= SIMULATED_CELL_READY_AT
                : robot.vision.isRedScoringScorable();
    }

    private Command shot(String label) {
        return PATH_ONLY ? autoCommands.delayCommand(SHOOT_SECONDS)
                : autoCommands.shootContinuousCommandAuto(robot, label,
                autoShooting_low, value -> flywheelSpinningForShot = value);

    }

    private Command firstVolley() {
        return new SequentialGroup(
                new LambdaCommand()
                        .setStart(() -> {
                            follower.stop();
                            phaseStatus = "2. Waiting for scoring CELL";
                        })
                        .setIsDone(() -> cellReady() || !canStartShot()),
                new IfElseCommand(() -> cellReady() && canStartShot(),
                        new SequentialGroup(
                                autoCommands.phaseCommand("2. First volley"),
                                shot("First shoot"),
                                new InstantCommand(() -> firstVolleyCompleted = true)),
                        autoCommands.phaseCommand("First volley skipped - deadline")));
    }

    private Command flowerCycle() {
        Command collect = PATH_ONLY ? autoCommands.delayCommand(COLLECT_SECONDS)
                : autoCommands.pushIntakeCommand(robot,0.3,0.2,PathUtility.COLLECT_MAX_TIME/2);
                /*new ParallelGroup(
                autoCommands.manualDriveCommand("Push Toward Flower", 0.30, 0, 0, COLLECT_SECONDS),
                autoCommands.intakeCommand(robot, "Collect Pollens", 1.0, COLLECT_SECONDS));*/
        return new SequentialGroup(
                new InstantCommand(() -> cycleDecision = "Execute second cycle"),
                autoCommands.phaseCommand("3. Drive to turning point"),
                autoCommands.followPathCommand(paths.driveToTurningPoint, PathUtility.PATH_MIN_TIME),
                autoCommands.phaseCommand("3. Turn toward FLOWER"),
                autoCommands.turnToPoseCommand(paths.turningPose90, PathUtility.HEADING_TOLERANCE),
                PATH_ONLY ? autoCommands.phaseCommand("4. Approach FLOWER")
                        : autoCommands.lowerRampCommand(robot, "Lower ramp"),
                autoCommands.followPathCommand(paths.driveToFlower, PathUtility.PATH_MIN_TIME),
                autoCommands.phaseCommand("4. Collect"),
                collect,
                PATH_ONLY ? autoCommands.phaseCommand("5. Return")
                        : autoCommands.raiseRampCommand(robot, "Raise ramp"),
                autoCommands.followPathCommand(paths.flowerToTurningPoint, PathUtility.PATH_MIN_TIME),
                autoCommands.phaseCommand("5. Turn toward CELL"),
                autoCommands.turnToPoseCommand(paths.turningPose270, PathUtility.HEADING_TOLERANCE),
                autoCommands.followPathCommand(paths.turningPointToScoring, PathUtility.PATH_MIN_TIME),
                new IfElseCommand(() -> cellReady() && canStartShot(),
                        new SequentialGroup(autoCommands.phaseCommand("6. Second volley"),
                                shot("Second shoot")),
                        autoCommands.phaseCommand("Second volley skipped - CELL or time")));
    }

    @Override
    public void onStartButtonPressed() {
        autoTimer.reset();
        emergencyParkTriggered = normalParkStarted = autoTerminated = parkFinished = firstVolleyCompleted = false;
        cycleDecision = "Pending";
        new SequentialGroup(
                autoCommands.phaseCommand("1. Approach"),
                autoCommands.followPathCommand(paths.initialApproach, PathUtility.PATH_MIN_TIME),
                firstVolley(),
                new IfElseCommand(() -> firstVolleyCompleted && remainingTime() >= secondCycleBudget(),
                        flowerCycle(),
                        new InstantCommand(() -> cycleDecision = "Skip second cycle - no first volley or insufficient time")),
                new InstantCommand(() -> {
                    normalParkStarted = true;
                    phaseStatus = "7. Normal parking";
                    stopShootingHardware();
                }),
                autoCommands.followPathCommand(paths.scoringToPark, PathUtility.PATH_MIN_TIME),
                new InstantCommand(() -> finishPark(false))
        ).schedule();
    }

    private boolean validPose(Pose p) {
        return p != null && Double.isFinite(p.x()) && Double.isFinite(p.y())
                && Double.isFinite(p.heading());
    }

    private void finishPark(boolean emergency) {
        Pose p = follower.pose();
        //parkFinished = validPose(p) && Math.hypot(p.x() - paths.parkPose.x(),
          //      p.y() - paths.parkPose.y()) <= PARK_TOLERANCE_IN;
       // if (parkFinished)
        robot.saveAutonomousEndPose(p);
        follower.stop();
        stopShootingHardware();
        phaseStatus = parkFinished ? (emergency ? "Emergency Parking Finished" : "Normal Parking Finished")
                : "Parking position unconfirmed";
    }

    @Override
    public void onUpdate() {
        if (autoTerminated) return;
        if (remainingTime() <= 0) {
            autoTerminated = true;
            CommandManager.INSTANCE.cancelAll();
            follower.stop();
            stopShootingHardware();
            phaseStatus = parkFinished ? "Parked - time expired" : "Time expired - parking unconfirmed";
            telemetry.addData("Phase", phaseStatus);
            telemetry.update();
            return;
        }
        if (!parkFinished) follower.update();
        if (!emergencyParkTriggered && !parkFinished
                && (!normalParkStarted || !follower.isBusy())
                && remainingTime() <= PARK_RESERVE_SECONDS) {
            emergencyParkTriggered = true;
            CommandManager.INSTANCE.cancelAll();
            follower.stop();
            stopShootingHardware();
            phaseStatus = "EMERGENCY PARK";
            Pose current = follower.pose();
            if (validPose(current)) {
                new SequentialGroup(
                        autoCommands.followPathCommand(paths.emergencyPark(current), PathUtility.PATH_MIN_TIME),
                        new InstantCommand(() -> finishPark(true))).schedule();
            } else {
                phaseStatus = "Emergency Parking - Invalid Pose";
                driveDiagnostics.stopAllMotors();
            }
        }
        telemetry.addData("Phase", phaseStatus);
        telemetry.addData("Time remaining", "%.2f s", remainingTime());
        telemetry.addData("Second cycle budget", "%.2f s", secondCycleBudget());
        telemetry.addData("Second cycle decision", cycleDecision);
        telemetry.addData("First volley completed", firstVolleyCompleted);
        telemetry.addData("Pose", PathUtility.formatPose(follower.pose()));
        telemetry.addData("CELL ready", cellReady());
        telemetry.addData("Park finished", parkFinished);
        telemetry.addData("Emergency Park", emergencyParkTriggered);
        telemetry.update();
    }

    @Override
    public void onStop() {
        autoTerminated = true;
        CommandManager.INSTANCE.cancelAll();
        if (follower != null) follower.stop();
        stopShootingHardware();
        robot.vision.close();
    }

    private void stopShootingHardware() {
        flywheelSpinningForShot = false;
        robot.turret.disableRotation();
        robot.transfer.stop();
        robot.blocker.close();
        robot.flywheel.stop();
        if (!PATH_ONLY) robot.intakeRamp.raise();
    }
}
