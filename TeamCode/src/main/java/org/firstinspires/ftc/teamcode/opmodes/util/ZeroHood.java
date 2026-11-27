package org.firstinspires.ftc.teamcode.opmodes.util;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Hood;


@Utility(description = "Lower the hood to the bottom")
public class ZeroHood extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(Hood.DOWN_POSITION);

        waitForStart();
    }
}
