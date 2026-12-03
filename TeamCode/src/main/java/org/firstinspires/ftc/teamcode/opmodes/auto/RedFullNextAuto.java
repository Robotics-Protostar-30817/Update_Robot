package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.commands.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.auto.*;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.utility.FlywheelConfig;
import org.firstinspires.ftc.teamcode.utility.ShootingConfig;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.CommandManager;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import java.util.Locale;

@Autonomous(name="Red Full Field - Next", group="Autonomous")
public class RedFullNextAuto extends NextFTCOpMode {
    // TEST ONLY until cross-field and emergency routes are
    //validated.

    private static final Vision.Cell.Color TARGET_COLOR = Vision.Cell.Color.RED;
    private static final double PARK_RESERVE_SECONDS = 6.0;
    //private static final double VISION_TIMEOUT = 1.5;
    private static final double FLOOR_SIM_SECONDS = 0.5;
    private static final double PARK_POSITION_TOL = 2.0;
    private static final double PARK_HEADING_TOL = 8.0;
    private final Robot robot = Robot.INSTANCE;
    private final ElapsedTime timer = new ElapsedTime(), checkTimer = new ElapsedTime();
    private Follower follower;
    private RedAudiencePaths audience;
    private RedScoringPaths scoring;
    private AutoCommands commands;
    private String status = "INIT";
    private boolean shotActive, done, emergency, stepDone;
    private int audienceShots;
    private enum Phase { PRELOAD, AUD_FLOWER, AUD_CHECK, AUD_SHOT, FLOOR,
        CROSS, SCOR_CHECK, SCOR_SHOT, SCOR_FLOWER, SCOR_SECOND_CHECK,
        SCOR_SECOND_SHOT, PARK, EMERGENCY, FINISHED }
    private enum CellState { SCORABLE, NOT_SCORABLE }
    private Phase phase;
    private CellState observation = CellState.NOT_SCORABLE;
    private final ElapsedTime observationTimer = new ElapsedTime();

    public RedFullNextAuto() {
        addComponents(new SubsystemComponent(robot.shooterAndVisionSubsystems()));
    }
    @Override public void onInit() {
        robot.clearAutonomousEndPose();
        follower = Constants.create(hardwareMap);
        audience = new RedAudiencePaths();
        scoring = new RedScoringPaths();
        follower.setPose(audience.startPose);
        follower.update();
        robot.initShooterAndVision(hardwareMap, telemetry,
                //TARGET_COLOR,
                //Vision.Cell.Location.AUDIENCE,
                true);
        robot.turret.holdForward();
        commands = new AutoCommands(follower, timer, () -> status, s -> status = s);
        telemetry.addLine("TEST: verify cross-field and parking clearance first");
        telemetry.update();
    }
    @Override public void onStartButtonPressed() {
        timer.reset(); done=false; emergency=false; audienceShots=1;
        run(Phase.PRELOAD,
                new ParallelGroup(
                        path(audience.initialApproach),
                        warm()),
                shot("Audience preload"));
    }
    /*
    private Command path(com.pedropathing.paths.Path p) {
        return commands.followPathCommand(p, PathUtility.PATH_MIN_TIME);
    }
    private Command warm() {
        return commands.idleFlywheelCommand(robot, FlywheelConfig.IDLE_VELOCITY,"Warm up");
    }
    private Command shot(String label) {
        return commands.shootContinuousCommandAuto(robot,label,ShootingConfig.autoShooting,v -> shotActive=v);
    }
    */

    private void run(Phase next, Command... steps) {
        phase=next; status=next.name(); stepDone=false;
        Command[] sequence = java.util.Arrays.copyOf(steps, steps.length+1);
        sequence[steps.length]=new InstantCommand(() -> stepDone=true);
        new SequentialGroup(sequence).schedule();
    }
    private void check(Phase next) {
        follower.stop(); phase=next; status=next.name(); stepDone=false;
        checkTimer.reset(); observationTimer.reset(); observation=CellState.NOT_SCORABLE;
    }
    /*
    private CellState readCell(boolean scoringCell) {
        boolean yes=false, no=false;
        for (AprilTagDetection d : robot.vision.getDetections()) {
            if (!(d instanceof AprilTagClusterDetection) || d.metadata==null || d.metadata.name==null || d.ftcPose==null) continue;
            String name=d.metadata.name.toUpperCase(Locale.ROOT);
            if (!name.contains("RED") || !name.contains(scoringCell?"SCORING":"AUDIENCE")) continue;
            if (!Double.isFinite(d.ftcPose.roll)) continue;
            if (robot.vision.isCellScorable((AprilTagClusterDetection)d)) yes=true; else no=true;
        }
        return yes==no?CellState.UNKNOWN:yes?CellState.SCORABLE:CellState.NOT_SCORABLE;
    }
    private CellState confirmedCell(boolean scoringCell) {
        CellState current=readCell(scoringCell);
        if(current!=observation){observation=current; observationTimer.reset();}
        return current!=CellState.UNKNOWN && observationTimer.seconds()>=0.25?current:CellState.UNKNOWN;
    }
    */
    private void audienceFlower() {
        run(Phase.AUD_FLOWER,
                new ParallelGroup(
                        path(audience.driveToFlower),
                        commands.lowerRampCommand(robot,"Lower ramp")
                ),
                new ParallelGroup(
                        commands.manualDriveCommand("Push toward flower",.20,0,0,PathUtility.COLLECT_MAX_TIME),
                        commands.intakeCommand(robot,"Audience flower",1,PathUtility.COLLECT_MAX_TIME)
                ),
                new ParallelGroup(path(audience.flowerToAudience),
                        commands.raiseRampCommand(robot,"Raise ramp"),
                        warm()
                )
        );
    }
    private void cross() {
        // Provisional straight cross-field route: verify clearance from all field obstacles.
        Pose from=follower.pose();
        if(!valid(from)){
            park(true);
            return;
        }
        run(Phase.CROSS,
            new ParallelGroup(
                    path(Paths.line(from,audience.shootPose).linear(from,scoring.scoringPose)),
                    warm()
            )
        );
    }
    private void scoringFlower() {
        run(Phase.SCOR_FLOWER,
                path(scoring.driveToTurningPoint),
                commands.turnToPoseCommand(scoring.turningPose90,PathUtility.HEADING_TOLERANCE),
                new ParallelGroup(
                        path(scoring.driveToFlower),
                        commands.lowerRampCommand(robot,"Lower ramp")
                ),
                new ParallelGroup(
                        commands.manualDriveCommand("Push toward flower",.20,0,0,
                                PathUtility.COLLECT_MAX_TIME),
                        commands.intakeCommand(robot,"Scoring flower",1,PathUtility.COLLECT_MAX_TIME)
                ),
                path(scoring.flowerToTurningPoint),
                commands.turnToPoseCommand(scoring.turningPose270,PathUtility.HEADING_TOLERANCE),
                new ParallelGroup(
                        path(scoring.turningPointToScoring),
                        commands.raiseRampCommand(robot,"Raise ramp"),
                        warm()
                )
        );
    }
    private void stopShooter(){
        shotActive=false;
        robot.transfer.stop();
        robot.blocker.close();
        robot.flywheel.stop();
        robot.intakeRamp.raise();
    }
    private static boolean valid(Pose p){
        return p!=null && Double.isFinite(p.x())
                && Double.isFinite(p.y()) && Double.isFinite(p.heading())
                && p.x()>=0 && p.x()<72 && p.y()>=0 && p.y()<=144;
    }
    private void park(boolean urgent){
        CommandManager.INSTANCE.cancelAll();
        follower.stop(); stopShooter(); robot.turret.stop();
        emergency=urgent; robot.clearAutonomousEndPose();
        Pose p=follower.pose();
        if(!valid(p)){finish(false);return;}
        // Use scoring-side loading zone for both normal and emergency parking.
        run(
                urgent?Phase.EMERGENCY:Phase.PARK,
                path(scoring.emergencyPark(p))
        );
    }
    private void finish(boolean normal){
        CommandManager.INSTANCE.cancelAll(); follower.stop();
        stopShooter(); robot.turret.stop();

        Pose p=follower.pose(), goal=scoring.parkPose;
        /*
        if(normal && valid(p) && Math.hypot(p.x()-goal.x(),p.y()-goal.y())<=PARK_POSITION_TOL &&
                Math.abs(Math.toDegrees(Math.atan2(Math.sin(p.heading()-goal.heading()),
                        Math.cos(p.heading()-goal.heading()))))<=PARK_HEADING_TOL)
            robot.saveAutonomousEndPose(p);
        else
            robot.clearAutonomousEndPose();

         */
        robot.saveAutonomousEndPose(p);
        done=true; phase=Phase.FINISHED; status="Finished";
    }

    @Override public void onUpdate(){
        if(done)return;
        if(timer.seconds()>=PathUtility.AUTO_SECONDS){
            finish(false);
            return;
        }

        follower.update();
        if(!emergency && timer.seconds()>=PathUtility.AUTO_SECONDS-PARK_RESERVE_SECONDS){
            park(true);
            return;
        }

        switch(phase){
            case PRELOAD: if(stepDone)
                            audienceFlower();
                          break;
            case AUD_FLOWER:
                case FLOOR: if(stepDone)
                                check(Phase.AUD_CHECK);
                            break;
            case AUD_CHECK: {
                //CellState c=confirmedCell(false);
                if (robot.vision.isRedAudienceScorable()){
                    audienceShots++;
                    run(Phase.AUD_SHOT,
                            shot("Audience retry "+audienceShots)
                    );
                } else
                    cross();
                break;
            }
            case AUD_SHOT: if(stepDone){
                // Placeholder: no motion, no actual collection. Replace with tested floor routine.
                run(Phase.FLOOR,
                        new InstantCommand(() -> {follower.stop();stopShooter();
                            status="SIMULATED floor collection";}),
                        commands.delayCommand(FLOOR_SIM_SECONDS)
                );
                }
                break;
            case CROSS: if(stepDone)
                            check(Phase.SCOR_CHECK);
                        break;
            case SCOR_CHECK:
            case SCOR_SECOND_CHECK: {
                if (robot.vision.isRedScoringScorable())
                    run(phase==Phase.SCOR_CHECK?Phase.SCOR_SHOT:Phase.SCOR_SECOND_SHOT,shot("Scoring shot"));
                break;
            }
            case SCOR_SHOT: if(stepDone)scoringFlower();
                            break;
            case SCOR_FLOWER: if(stepDone)check(Phase.SCOR_SECOND_CHECK);
                            break;
            case SCOR_SECOND_SHOT: if(stepDone)park(false);
                            break;
            case PARK:
            case EMERGENCY: if(stepDone)finish(phase==Phase.PARK);
                            break;
            default: break;
        }
        telemetry.addData("Phase",phase);telemetry.addData("Status",status);
        telemetry.addData("Time","%.2f",timer.seconds());telemetry.addData("Vision",observation);
        telemetry.addData("Audience volleys requested",audienceShots);telemetry.addData("Emergency",emergency);
        telemetry.addData("Flywheel actual",robot.flywheel.getVelocity());telemetry.addData("Shooting",shotActive);
        telemetry.addData("Pose",PathUtility.formatPose(follower.pose()));telemetry.update();
    }

    private Command path(com.pedropathing.paths.Path p) {
        return commands.followPathCommand(p, PathUtility.PATH_MIN_TIME);
    }
    private Command warm() {
        return commands.idleFlywheelCommand(robot, FlywheelConfig.IDLE_VELOCITY,"Warm up");
    }
    private Command shot(String label) {
        return commands.shootContinuousCommandAuto(robot,label,ShootingConfig.autoShooting,v -> shotActive=v);
    }

    @Override public void onStop(){
        CommandManager.INSTANCE.cancelAll();if(follower!=null)follower.stop();stopShooter();robot.turret.stop();
        if(!done)robot.clearAutonomousEndPose();robot.vision.close();
    }
}
