package org.firstinspires.ftc.teamcode.opmodes.util;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Servo;


@Utility(description = "Set both flower servos to 0.5 for easier flower arm installation")
public class ZeroFlowerDescorer extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Servo left = hardwareMap.get(Servo.class, "leftFlower");
        Servo right = hardwareMap.get(Servo.class, "rightFlower");
        right.setDirection(Servo.Direction.REVERSE);

        left.setPosition(0.5);
        right.setPosition(0.5);

        waitForStart();
    }
}
