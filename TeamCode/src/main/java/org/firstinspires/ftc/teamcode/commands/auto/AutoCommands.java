package org.firstinspires.ftc.teamcode.commands.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.auto.DriveDiagnostics;
import org.firstinspires.ftc.teamcode.subsystems.CompleteShooter;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

import java.util.function.Consumer;
import java.util.function.Supplier;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.conditionals.IfElseCommand;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.commands.utility.LambdaCommand;

public class AutoCommands {

    private final Follower follower;
    private final Vision vision;
    private final DriveDiagnostics driveDiagnostics;
    private final ElapsedTime autoTimer;

    private final Supplier<String> getPhase;
    private final Consumer<String> setPhase;

    public AutoCommands(
            Follower follower,
            Vision vision,
            DriveDiagnostics diagnostics,
            ElapsedTime autoTimer,
            Supplier<String> getPhase,
            Consumer<String> setPhase
    ) {
        this.follower = follower;
        this.vision = vision;
        this.driveDiagnostics = diagnostics;
        this.autoTimer = autoTimer;
        this.getPhase = getPhase;
        this.setPhase = setPhase;
    }

    private void log(String event) {
        if (driveDiagnostics != null) {
            driveDiagnostics.log(autoTimer.seconds(), getPhase.get(), event, follower);
        }
    }

    public Command phaseCommand(String label) {
        return new InstantCommand(() -> {
            setPhase.accept(label);
            log("Phase Started");
        });
    }

    public Command followPathCommand(Path path) {
        ElapsedTime timer = new ElapsedTime();
        return new LambdaCommand()
                .setStart(() -> {
                    timer.reset();
                    log("Path Started");
                    follower.follow(path);
                })
                .setIsDone(() -> timer.seconds() >= 0.05 && !follower.isBusy())
                .setStop(interrupted -> {
                    Pose before = follower.pose();
                    if (interrupted) follower.stop();
                    Pose after = follower.pose();
                    log(interrupted ? "Path Interrupted" : "Path Finished");
                    if (driveDiagnostics != null) {
                        driveDiagnostics.logPoseDifference(autoTimer.seconds(), getPhase.get(), before, after);
                    }
                });
    }

    public Command waitForScoringThenShootCommand(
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
                    log("Vision Wait Started");
                })
                .setIsDone(() -> {
                    if (vision.isRedScoringScorable()) {
                        cellFound[0] = true;
                        return true;
                    }
                    return waitTimer.seconds() >= timeoutSeconds;
                })
                .setStop(interrupted -> {
                    String event;
                    if (interrupted) {event = "Vision Wait Interrupted";
                    } else if (cellFound[0]) {
                        event = String.format("Scorable Cell Found (%.2fs)", waitTimer.seconds());
                    } else {
                        event = String.format("Vision Wait Timed Out (%.2fs)", waitTimer.seconds());
                    }
                    log(event);
                });

        // 2. Branch using the cached detection result
        Command shootOrSkip = new IfElseCommand(
                () -> cellFound[0] && vision.getBestCell(color, location) != null,
                new SequentialGroup(
                        phaseCommand(label + " - Shooting"),
                        shootingCommand,
                        new InstantCommand(() -> log("Shooting Command Finished"))
                ),
                new InstantCommand(() -> {
                    setPhase.accept(label + " - Skip Shooting");
                    log("No Scorable Cell");
                })
        );
        return new SequentialGroup(waitForCell, shootOrSkip);
    }

    /**
     * Waits for flywheel to reach SHOT_FLYWHEEL_RPM, opens blocker, feeds for FEED_DURATION_SECONDS,
     * then closes blocker and stops the upper feed motor.
     */
    /**
     * Executes a fixed shooting volley.
     *
     * Stage 0: Wait for flywheel to reach target RPM.
     * Stage 1: Open blocker and wait until ready.
     * Stage 2: Feed pollen for the specified duration.
     *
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

                    log("Shooting Started");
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

                            log("Flywheel Ready - Blocker Opening");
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

                            log("Blocker Ready - Feeding Started");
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

                        log("Shooting Interrupted");

                    } else if (step[0] == 2
                            && stageTimer.seconds()
                            >= feedDurationSeconds) {

                        log("Shooting Completed");

                    } else {

                        setFlywheelSpinningForShot.accept(false);

                        robot.flywheel.setFlywheelRPM(
                                CompleteShooter.IDLE_FLYWHEEL_RPM
                        );

                        log("Shooting Timed Out - Stage " + step[0]);
                    }
                });
    }
    /*
    private Command spinUpFlywheelCommand() {
        return new InstantCommand(() -> {
            flywheelSpinningForShot = true;
            robot.flywheel.setFlywheelRPM(SHOT_FLYWHEEL_RPM);
        });
    }
*/
    /*
    private Command idleFlywheelCommand() {
        return new InstantCommand(() -> {
            flywheelSpinningForShot = false;
            robot.flywheel.setFlywheelRPM(IDLE_FLYWHEEL_RPM);
        });
    }

    private Command stopFlywheelCommand(){
        return new InstantCommand(()-> robot.flywheel.setFlywheelRPM(0));
    }
*/
}