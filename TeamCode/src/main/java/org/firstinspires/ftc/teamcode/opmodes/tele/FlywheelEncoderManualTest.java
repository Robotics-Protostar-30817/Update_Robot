package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name="Flywheel Encoder Manual Test", group="Test")
public final class FlywheelEncoderManualTest extends OpMode {
    private static final double STEP=50, MAX_TARGET=1300, MIN_VOLTAGE=10;
    private static final double MAX_SECONDS=5, STARTUP_SECONDS=.5;
    private static final PIDFCoefficients PIDF=new PIDFCoefficients(10,3,0,11.7);
    private DcMotorEx motor;
    private final ElapsedTime timer=new ElapsedTime();
    private double target=1100, peakVelocity, peakCurrent, minVoltage, lastVelocity;
    private int startPosition;
    private boolean running;
    private String status="Idle";

    @Override public void init(){
        motor=hardwareMap.get(DcMotorEx.class,"flywheel");
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,PIDF);
        minVoltage=Double.NaN;
        telemetry.addLine("A: test | B: stop | Dpad up/down: velocity");
        telemetry.addLine("Unload and verify motor rotates freely before testing.");
        telemetry.update();
    }
    private double voltage(){
        double min=Double.POSITIVE_INFINITY;
        for(VoltageSensor s:hardwareMap.voltageSensor){
            double v=s.getVoltage();
            if(!Double.isFinite(v)||v<=0) return Double.NaN;
            min=Math.min(min,v);
        }
        return Double.isFinite(min)?min:Double.NaN;
    }
    @Override public void loop(){
        double v=voltage();
        if(gamepad1.b){finish("Driver stop");}
        else if(!running){
            if(gamepad1.dpadUpWasPressed()) target=Math.min(MAX_TARGET,target+STEP);
            if(gamepad1.dpadDownWasPressed()) target=Math.max(100,target-STEP);
            if(gamepad1.aWasPressed()){
                if(!Double.isFinite(v)||v<MIN_VOLTAGE) status="Start refused: voltage";
                else {
                    motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,PIDF);
                    startPosition=motor.getCurrentPosition();
                    peakVelocity=peakCurrent=lastVelocity=0; minVoltage=v;
                    timer.reset(); running=true; status="Running";
                    motor.setVelocity(target);
                }
            }
        }
        double actual=motor.getVelocity(), current=motor.getCurrent(CurrentUnit.AMPS);
        int position=motor.getCurrentPosition();
        if(running){
            lastVelocity=actual;
            peakVelocity=Math.max(peakVelocity,Math.abs(actual));
            peakCurrent=Math.max(peakCurrent,current);
            if(Double.isFinite(v)) minVoltage=Math.min(minVoltage,v);
            if(!Double.isFinite(v)||v<MIN_VOLTAGE) finish("Low/invalid voltage");
            else if(!Double.isFinite(actual)||!Double.isFinite(current)) finish("Invalid feedback");
            else if(Math.abs(actual)>1500) finish("Overspeed");
            else if(timer.seconds()>=STARTUP_SECONDS && (Math.abs(actual)<10 || Math.abs(position-startPosition)<5)) finish("No rotation / encoder feedback");
            else if(timer.seconds()>=MAX_SECONDS) finish("Test complete");
        }
        telemetry.addData("Status",status);
        telemetry.addData("Mode",motor.getMode());
        telemetry.addData("Selected / commanded","%.0f / %.0f",target,running?target:0);
        telemetry.addData("Actual velocity","%.1f ticks/s",actual);
        telemetry.addData("Encoder position",position);
        telemetry.addData("Current / peak A","%.2f / %.2f",current,peakCurrent);
        telemetry.addData("Voltage / test minimum","%.2f / %.2f",v,minVoltage);
        telemetry.addData("Test peak / last velocity","%.1f / %.1f",peakVelocity,lastVelocity);
        telemetry.addData("PIDF",motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER));
        telemetry.addLine("A start | B stop | Up/down +/-50 (stopped)");
        telemetry.update();
    }
    private void finish(String reason){
        motor.setPower(0); running=false; status=reason;
    }
    @Override public void stop(){if(motor!=null) finish("OpMode stopped");}
}

