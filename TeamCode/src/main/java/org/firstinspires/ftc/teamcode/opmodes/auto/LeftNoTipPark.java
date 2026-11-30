package org.firstinspires.ftc.teamcode.opmodes.auto;


import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.groups.Groups.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;


@Autonomous(name = "Park only | L Start", preselectTeleOp = "Teleop")
public class LeftNoTipPark extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(this);

        waitForStart();

        robot.resetForAutonomous();
        robot.start();

        robot.drivetrain.setPose(Paths.StartToPark.get(0));

        Scheduler.schedule(sequential(
                robot.follow(Paths.StartToPark),

                robot.disable()
        ));

        while (opModeIsActive()) {
            robot.periodic();
            robot.debug();
        }
    }

    public static class Paths {
        private static final PoseFactory p = PoseFactory.degrees();
        public static final Path StartToPark = line(
                p.of(17.500, 134.500, 0.0),
                p.of(10.980, 123.457, 0.0)
        ).constant(Math.toRadians(0));
    }
}
