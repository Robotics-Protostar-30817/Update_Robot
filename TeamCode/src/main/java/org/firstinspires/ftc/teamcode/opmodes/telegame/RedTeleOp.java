package org.firstinspires.ftc.teamcode.opmodes.telegame;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@TeleOp(name="Red One Driver Auto Aim", group="TeleOp")
public final class RedTeleOp extends TwoDriversTeleOpNew {
    @Override protected boolean blue() { return false; }
}
