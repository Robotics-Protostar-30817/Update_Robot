package org.firstinspires.ftc.teamcode.commands.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import android.util.Log;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.auto.DriveDiagnostics;
import org.firstinspires.ftc.teamcode.subsystems.CompleteShooter;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.subsystems.IntakeRamp;

import org.firstinspires.ftc.teamcode.utility.FlywheelConfig;
import org.firstinspires.ftc.teamcode.utility.ShootingConfig;

import java.util.function.Consumer;
import java.util.function.Supplier;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.commands.utility.LambdaCommand;

public class AutoCommands {

    private final Follower follower;
    //private final Vision vision;
  //  private final DriveDiagnostics driveDiagnostics;
    private final ElapsedTime autoTimer;

    private final Supplier<String> getPhase;
    private final Consumer<String> setPhase;

    public static boolean ENABLE_LOGS = true; // Set to false for competition matches


    public AutoCommands(
            Follower follower,
            // Vision vision,
            //DriveDiagnostics diagnostics,
            ElapsedTime autoTimer,
            Supplier<String> getPhase,
            Consumer<String> setPhase
    ) {
        this.follower = follower;
        //  this.vision = vision;
        //this.driveDiagnostics = diagnostics;
        this.autoTimer = autoTimer;
        this.getPhase = getPhase;
        this.setPhase = setPhase;
    }

    /*
    private void log(String event) {
        if (driveDiagnostics != null) {
            driveDiagnostics.log(autoTimer.seconds(), getPhase.get(), event, follower);
        }
    }*/

    public Command phaseCommand(String label) {
        return new InstantCommand(() -> {
            setPhase.accept(label);
          //  log("Phase Started");
        });
    }

    public Command delayCommand(double timeout) {
        return new Delay(timeout);
    }

    public Command turnToPoseCommand(Pose p, double allowed_error) {
        //ElapsedTime timer = new ElapsedTime();
        return new LambdaCommand()
                .setStart(() -> {
          //          timer.reset();
                  //  log("Turn");
                    follower.hold(p);
                })
                .setIsDone(() -> {
                    double error = Math.atan2(
                            Math.sin(p.heading() - follower.pose().heading()),
                            Math.cos(p.heading() - follower.pose().heading())
                    );
                    return Math.abs(Math.toDegrees(error)) < allowed_error; //|| timer.seconds() >= timeout;
                })
                .setStop(interrupted -> {
                    if (interrupted) {
                        follower.stop();
                    }
                });
    }

    public Command followPathCommand(Path path, double min_time) {
        ElapsedTime timer = new ElapsedTime();
        return new LambdaCommand()
                .setStart(() -> {
                    timer.reset();
                  //  log("Path Started");
                    follower.follow(path);
                })
                .setIsDone(() -> timer.seconds() >= min_time && !follower.isBusy())
                .setStop(interrupted -> {
                    Pose before = follower.pose();
                    if (interrupted) follower.stop();
                    Pose after = follower.pose();
                   // log(interrupted ? "Path Interrupted" : "Path Finished");
                  //  if (driveDiagnostics != null) {
                  //      driveDiagnostics.logPoseDifference(autoTimer.seconds(), getPhase.get(), before, after);
                   // }
                });
    }

    public Command pushIntakeCommand(Robot robot, double forward, double lateral, double push_timeout){
        return new ParallelGroup(
                new SequentialGroup(
                        manualDriveCommand("Forward and Left",
                                forward, lateral, 0, push_timeout),

                        manualDriveCommand("Forward and Right",
                                forward, -lateral, 0, push_timeout)
                ),
                intakeCommand(
                        robot, "Collect Pollens", 1.0, 2*push_timeout)
        );
    }

    public Command waitForScoringThenShootCommand(
            Vision vision,
            Vision.Cell.Color color,
            Vision.Cell.Location location,
            String label,
            Command shootingCommand) {

        ElapsedTime waitTimer = new ElapsedTime();

        Command waitForCell = new LambdaCommand()
                .setStart(() -> { waitTimer.reset();
                    setPhase.accept(label + " - Waiting for Scorable Cell");
                    follower.stop();
                   // log("Vision Wait Started");
                })
                .setIsDone(() -> vision.getBestCell(color, location) != null)
                .setStop(interrupted -> {
                    String event = interrupted ? "Vision Wait Interrupted" : "Scorable Cell Found";
                  //  log(String.format("%s (%.2fs)", event, waitTimer.seconds()));
                });

        //Command waitForCell = new Delay(1);
        return new SequentialGroup(
                waitForCell,
                phaseCommand(label + " - Shooting"),
                shootingCommand
               // new InstantCommand(() -> log("Shooting Command Finished"))
        );
    }

    //for simulation, shooting is skipped to finish all paths
    public Command SimulatedWaitForScoringThenShootCommand(Vision vision,
                                                           Vision.Cell.Color color,
                                                           Vision.Cell.Location location,
                                                           double timeoutSeconds,
                                                           String label,
                                                           Command shootingCommand) {
        ElapsedTime waitTimer = new ElapsedTime();
        final boolean[] cellFound = {false};

        // 1. Wait until a Red cell is in SCORING or the timeout expires

        Command waitForCell = new LambdaCommand()
                .setStart(() -> {
                    waitTimer.reset();
                    cellFound[0] = false;
                    setPhase.accept(label + " - Waiting for Scorable Cell");
                  //  log("Vision Wait Started");
                })
                .setIsDone(() -> {
                    if (vision.getBestCell(color, location) != null) {
                        cellFound[0] = true;
                        return true;
                    }
                    return waitTimer.seconds() >= timeoutSeconds;
                })
                .setStop(interrupted -> {
                    /*
                    String event;
                    if (interrupted) {
                        event = "Vision Wait Interrupted";
                    } else if (cellFound[0]) {
                        event = String.format("Scorable Cell Found (%.2fs)", waitTimer.seconds());
                    } else {
                        event = String.format("Vision Wait Timed Out (%.2fs)", waitTimer.seconds());
                    }*/
                   // log(event);
                });

        //Command waitForCell = new Delay(1);
        // 2. Branch using the cached detection result
        Command shootOrSkip = new IfElseCommand(
                () -> cellFound[0] && vision.getBestCell(color, location) != null,
                new SequentialGroup(
                        phaseCommand(label + " - Shooting"),
                        shootingCommand
                      //  new InstantCommand(() -> log("Shooting Command Finished"))
                ),
                new InstantCommand(() -> {
                    setPhase.accept(label + " - Skip Shooting");
                  //  log("No Scorable Cell");
                })
        );
        return new SequentialGroup(waitForCell, shootOrSkip);
    }

    /*
    public Command shootSimulatedCommand(
            String label,
            double shootDurationSeconds) {

        return new SequentialGroup(

                new InstantCommand(() -> {
                    setPhase.accept(label);
                    follower.stop();
                    log("Simulated Shooting Started");
                }),

                new Delay(shootDurationSeconds),

                new InstantCommand(() ->
                        log("Simulated Shooting Completed"))
        );
    }*/

    public Command shootSimulatedCommand(
            String label,
            double shootDurationSeconds) {

        ElapsedTime shootTimer = new ElapsedTime();

        return new LambdaCommand()
                .setStart(() -> {
                    shootTimer.reset();
                    setPhase.accept(label + " - Simulated Shooting");
                    follower.stop();
                   // log("Simulated Shooting Started");
                })
                .setIsDone(() -> shootTimer.seconds() >= shootDurationSeconds)
                .setStop(interrupted -> {
                    String result = interrupted
                            ? "Interrupted"
                            : "Completed";
                    setPhase.accept(label + " - " + result);
                    //log(String.format("Simulated Shooting %s (%.2fs)", result, shootTimer.seconds()));
                });
    }

    /**
     * Waits for flywheel to reach SHOT_FLYWHEEL_RPM, opens blocker, feeds for FEED_DURATION_SECONDS,
     * then closes blocker and stops the upper feed motor.
     */
    /**
     * Executes a fixed shooting volley.
     * <p>
     * Stage 0: Wait for flywheel to reach target RPM.
     * Stage 1: Open blocker and wait until ready.
     * Stage 2: Feed pollen for the specified duration.
     * <p>
     * Stops feeding and closes the blocker upon completion,
     * timeout, or interruption.
     */
    public Command shootFixedVolleyCommand(
            Robot robot,
            String label,
            double targetRPM,
            double feedDurationSeconds,
            double maxShotSeconds,
            Consumer<Boolean> setFlywheelSpinningForShot
    ) {

        ElapsedTime stateTimer = new ElapsedTime();
        ElapsedTime stageTimer = new ElapsedTime();

        // 0 = Waiting for flywheel
        // 1 = Waiting for blocker
        // 2 = Feeding
        final int[] step = {0};

        return new LambdaCommand()

                .setStart(() -> {

                    setPhase.accept(label);

                    stateTimer.reset();
                    stageTimer.reset();
                    step[0] = 0;

                    follower.stop();

                    robot.transfer.stopFeed();
                    robot.blocker.close();

                    setFlywheelSpinningForShot.accept(true);

                    robot.flywheel.setFlywheelRPM(targetRPM);

                  //  log("Shooting Started");
                })

                .setUpdate(() -> {

                    // Do not advance the shooting sequence
                    // after the overall timeout.
                    if (stateTimer.seconds() >= maxShotSeconds) {
                        return;
                    }

                    // Stage 0: Wait for flywheel readiness
                    if (step[0] == 0) {

                        if (robot.flywheel.isReadyToShoot()) {

                            robot.blocker.open();

                            stageTimer.reset();
                            step[0] = 1;

                       //     log("Flywheel Ready - Blocker Opening");
                        }

                        // Stage 1: Wait for blocker readiness
                    } else if (step[0] == 1) {

                        if (robot.blocker.isReady()
                                && stageTimer.seconds()
                                >= CompleteShooter.BLOCKER_OPEN_SECONDS
                                && robot.flywheel.isReadyToShoot()) {

                            robot.transfer.setFeedPower(
                                    CompleteShooter.FEED_POWER
                            );

                            stageTimer.reset();
                            step[0] = 2;

                         //   log("Blocker Ready - Feeding Started");
                        }
                    }
                })

                .setIsDone(() ->

                        (step[0] == 2
                                && stageTimer.seconds()
                                >= feedDurationSeconds)

                                || stateTimer.seconds() >= maxShotSeconds
                )

                .setStop(interrupted -> {

                    robot.transfer.stopFeed();
                    robot.blocker.close();

                    if (interrupted) {

                        setFlywheelSpinningForShot.accept(false);

                        robot.flywheel.setFlywheelRPM(
                                CompleteShooter.IDLE_FLYWHEEL_RPM
                        );

                     //   log("Shooting Interrupted");

                    } else if (step[0] == 2
                            && stageTimer.seconds()
                            >= feedDurationSeconds) {

                      //  log("Shooting Completed");

                    } else {

                        setFlywheelSpinningForShot.accept(false);

                        robot.flywheel.setFlywheelRPM(
                                CompleteShooter.IDLE_FLYWHEEL_RPM
                        );

                      //  log("Shooting Timed Out - Stage " + step[0]);
                    }
                });
    }

    /**
     * Continuous shooting with both transfer motors, using the existing PIDF.
     * All velocities are encoder ticks/sec. Durations are seconds.
     * The caller must initialize the shooter and prevent other commands from
     * writing to its motors while this command runs.
     *
     * @param robot                      Initialized robot instance
     * @param label                      Phase description (e.g. "Shoot Preload")
     * @param targetVelocity             Flywheel target in ticks/sec (e.g. 1300)
     * @param stableSeconds              Continuous stabilization time near target (e.g. 2.0)
     * @param maxShotSeconds             Overall command timeout (e.g. 7.0)
     * @param setFlywheelSpinningForShot Lambda expression updating the flywheel status flag
     * @return Command for continuous shooting
     */
    public Command shootContinuousCommand(
            Robot robot,
            String label,
            double targetVelocity,
            double errorTolerance,
            double stableSeconds,
            double maxShotSeconds,
            Consumer<Boolean> setFlywheelSpinningForShot) {

        final double feedPower = 1.0;

        ElapsedTime totalTimer = new ElapsedTime();
        ElapsedTime stableTimer = new ElapsedTime();
        //ElapsedTime feedTimer = new ElapsedTime();

        final boolean[] inBand = {false};
        final boolean[] feeding = {false};
        // final boolean[] invalidVelocity = {false};

        return new LambdaCommand()
                .setStart(() -> {
                    setPhase.accept(label + " - Spin Up");
                    follower.stop();
                    robot.transfer.stop();
                    robot.blocker.close();
                    robot.turret.setTargetAngle(0);
                    inBand[0] = false;
                    feeding[0] = false;
                    //   invalidVelocity[0] = false;

                    totalTimer.reset();
                    stableTimer.reset();
                    setFlywheelSpinningForShot.accept(true);
                    robot.flywheel.setVelocity(targetVelocity);
                  //  log("Continuous Shooting Started");
                })
                .setUpdate(() -> {
                    if (feeding[0]
                            || totalTimer.seconds() >= maxShotSeconds) {
                        return;
                    }

                    double actual = robot.flywheel.getVelocity();
                    //double error = Math.abs(actual - targetVelocity);
                    double error = actual-targetVelocity;
                    boolean notReady = (error<0 && Math.abs(error)>errorTolerance)? true:false;
                   // if (!Double.isFinite(actual)
                     //       || error > errorTolerance) {
                    if (!Double.isFinite(actual) ||notReady){
                        inBand[0] = false;
                      //  Log.i("SHOOT_DEBUG", String.format(
                     //////           "Outside Band: target=%.1f actual=%.1f error=%.1f",
                       //         targetVelocity, actual, error));
                        return;
                    }

                    if (!inBand[0]) {
                        stableTimer.reset();
                        inBand[0] = true;
                    }

                    /*
                    Log.i("SHOOT_DEBUG", String.format(
                            "In Band: actual=%.1f stable=%.3f/%.3f total=%.3f/%.3f",
                            actual,
                            stableTimer.seconds(),
                            stableSeconds,
                            totalTimer.seconds(),
                            maxShotSeconds));
*/
                    if (stableTimer.seconds() >= stableSeconds
                            && totalTimer.seconds() < maxShotSeconds) {

                     //   Log.i("SHOOT_DEBUG", "Opening blocker");

                        robot.blocker.open();

                    //    Log.i("SHOOT_DEBUG", "Blocker open command returned");

                        robot.transfer.setPower(feedPower);

                     //   Log.i("SHOOT_DEBUG", "Transfer started");
                       // robot.flywheel.setCoefficients(targetVelocity);
                        feeding[0] = true;

                        setPhase.accept(label + " - Continuous Feeding");
                    }
                    /*
                    // Stage 2: Already feeding.
                    // Continue feeding regardless of normal velocity drops.
                    if (feeding[0]|| totalTimer.seconds() >= maxShotSeconds) { return;}

                    double actual = robot.flywheel.getVelocity();
                    // Stage 1: Check flywheel velocity.
                    if (!Double.isFinite(actual)||
                            Math.abs(actual - targetVelocity) > errorTolerance) { inBand[0] = false;return;}

                    // First entry into the acceptable velocity range.
                    if (!inBand[0]) { stableTimer.reset(); inBand[0] = true; }

                    // Wait until velocity has remained stable.
                    if (stableTimer.seconds() >= stableSeconds && totalTimer.seconds() < maxShotSeconds) {
                        // Ensure sufficient time remains for feeding.
                        robot.blocker.open();
                        robot.transfer.setPower(feedPower);
                        //feedTimer.reset();
                        feeding[0] = true;
                        setPhase.accept(label + " - Continuous Feeding");
                        log("Blocker Opening - Both Transfer Motors Started");
                    }*/
                })
                .setIsDone(() -> totalTimer.seconds() >= maxShotSeconds)
                .setStop(interrupted -> {
                    robot.transfer.stop();
                    robot.blocker.close();
                    setFlywheelSpinningForShot.accept(false);
                    robot.flywheel.stop();

                    String result = interrupted ? "Interrupted"
                            : feeding[0] ? "Completed" : "Timeout Before Feeding";
                    setPhase.accept(label + " - " + result);
                 //   log(String.format("Continuous Shooting %s (%.2fs)", result, totalTimer.seconds()));
                });
    }

    public Command shootContinuousCommandAuto(
            Robot robot,
            String label,
            ShootingConfig.ShootingProfile profile,
            Consumer<Boolean> setFlywheelSpinningForShot) {

        return shootContinuousCommand(
                robot,
                label,
                profile.targetVelocity,
                FlywheelConfig.VELOCITY_TOLERANCE,
                profile.stableSeconds,
                profile.timeoutSeconds,
                setFlywheelSpinningForShot);
    }

    public Command idleFlywheelCommand(Robot robot, double targetVelocity, String label) {
        return new InstantCommand(() -> {
            robot.flywheel.setVelocity(targetVelocity);
          //  log(label);
        });
    }

    public Command stopFlywheelCommand(Robot robot, String Label) {
        return new InstantCommand(() -> {
            setPhase.accept(Label);
            robot.flywheel.setVelocity(0);
        });
    }

    public Command lowerRampCommand(Robot robot, String label){
        return new InstantCommand(()->{
            setPhase.accept("Lower IntakeRamp");
            robot.intakeRamp.lower();
        });
    }

    public Command raiseRampCommand(Robot robot, String label){
        return new InstantCommand(()->{
            setPhase.accept("Raise IntakeRamp");
            robot.intakeRamp.raise();
        });
    }

    public Command intakeCommand(
            Robot robot,
            String label,
            double intakePower,
            double maxIntakeSeconds) {

        ElapsedTime totalTimer = new ElapsedTime();
        final boolean[] collecting = {false};
        return new LambdaCommand()
                .setStart(() -> {
                    collecting[0] = false;
                    totalTimer.reset();
                    if (!robot.intakeRamp.isLowered()) {
                        robot.intakeRamp.lower();
                    }
                    robot.transfer.setPower(intakePower);

                    setPhase.accept(label + " - Lowering Ramp and start");
                  //  log("Intake Started - Lowering Ramp");
                })
                .setIsDone(() ->
                        totalTimer.seconds() >= maxIntakeSeconds
                )
                .setStop(interrupted -> {
                    robot.transfer.stop();
                    //robot.intakeRamp.raise();
                    String result = interrupted
                            ? "Interrupted" : "Completed";
                    setPhase.accept(label + " - " + result);
                  //  log(String.format("Intake %s (%.2f seconds)", result,
                   //         totalTimer.seconds()));
                });
    }

    public Command manualDriveCommand(
            String label,
            double forward,
            double lateral,
            double turn,
            double timeoutSeconds) {
        ElapsedTime timer = new ElapsedTime();
        return new LambdaCommand()
                .setStart(() -> {
                    timer.reset();
                    setPhase.accept(label);
                    follower.manual(forward, lateral, turn);
                //    log("Manual Drive Started");
                })
                .setIsDone(() ->
                        timer.seconds() >= timeoutSeconds
                )
                .setStop(interrupted -> {
                    follower.stop();
                    String result = interrupted
                            ? "Interrupted" : "Completed";
                 //   log("Manual Drive " + result);
                });
    }
}


