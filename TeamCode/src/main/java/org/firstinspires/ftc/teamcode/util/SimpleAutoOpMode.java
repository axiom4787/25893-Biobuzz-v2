package org.firstinspires.ftc.teamcode.util;


import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;



public abstract class SimpleAutoOpMode extends LinearOpMode {
    public Robot robot;

    @Override
    public void runOpMode() {
        robot = new Robot(this);

        onInit();

        robot.resetForAutonomous();

        waitForStart();

        onStart();

        robot.start();

        Command autoCommand = auto();
        Pose startPose = startPath().get(0);

        robot.drivetrain.setPose(startPose);

        autoCommand.schedule();

        while (opModeIsActive()) {
            robot.periodic();
            robot.debug();
        }
    }

    public abstract Command auto();

    public abstract Path startPath();

    public void onInit() {}

    public void onStart() {}
}
