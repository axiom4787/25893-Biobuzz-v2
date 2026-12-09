package org.firstinspires.ftc.teamcode.opmodes.auto;


import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.RobotConstants;


@Autonomous(name = "Solo | 2-Tip | R Start | Careful", preselectTeleOp = "Teleop")
public class SoloRightTwoTipCareful extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(this);

        waitForStart();

        robot.resetForAutonomous();
        robot.start();

        robot.shooter.state = Shooter.State.AUTO_VELOCITY;
        robot.turret.state = Turret.State.AUTO_AIM;

        robot.drivetrain.setPose(Paths.StartToGarden.get(0));

        Scheduler.schedule(sequential(
                waitUntil(robot.shooter::isReady),
                robot.shootAll(),

                sequential( // Move to the garden and wait to intake those pollen
                        robot.follow(Paths.StartToGarden),
                        waitMs(RobotConstants.GARDEN_INTAKE_TIME)
                ).raceWith( // ...while intaking from the ground
                        robot.collectGround()
                ),

                robot.follow(Paths.GardenToLeft),
                robot.shootAll(),

                sequential( // Move to flower, score, and move to goal
                        waitMs(500),
                        robot.follow(Paths.LeftToFar.with(PedroConstants.foresightConfig.maxPathSpeed.at(0.5))),

                        robot.shootAll(RobotConstants.FLOWER_INTAKE_TIME),

                        robot.follow(Paths.FarToClose),

                        robot.collectGround()
                                .raceWith(waitMs(RobotConstants.FLOWER_INTAKE_TIME)),

                        robot.follow(Paths.CloseToLeft)
                ).raceWith( // ...while the flower arm is down
                        robot.lowerFlowerArm()
                ),

                robot.shootAll(),

                robot.follow(Paths.LeftToPark),

                waitMs(1000),

                robot.disable()
        ));

        while (opModeIsActive()) {
            robot.periodic();
            robot.debug();
        }
    }

    public static class Paths {
        private static final PoseFactory p = PoseFactory.degrees();

        public static final Path StartToGarden = line(
                p.of(25.000, 9.500, 0.0),
                p.of(10.500, 9.500, 0.0)
        ).constant(Math.toRadians(180));

        public static final Path GardenToLeft = curve(
                p.of(10.500, 9.500, 0.0),
                p.of(31.900, 113.979, 0.0),
                p.of(48.500, 121.299, 0.0)
        ).linear(Math.toRadians(180), Math.toRadians(90));

        public static final Path LeftToFar = line(
                p.of(48.500, 121.299, 0.0),
                p.of(48.500, 127.500, 0.0)
        ).constant(Math.toRadians(90));

        public static final Path FarToClose = curve(
                p.of(48.500, 127.500, 0.0),
                p.of(26.135, 101.849, 0.0),
                p.of(28.188, 48.500, 0.0),
                p.of(16.000, 48.500, 0.0)
        ).heading(
                Interpolator.piecewise()
                        .until(0.2, Interpolator.constant(Math.toRadians(-270)))
                        .until(
                                0.8,
                                Interpolator.linear(Math.toRadians(90), Math.toRadians(180))
                        )
                        .until(1, Interpolator.constant(Math.toRadians(180)))
        );

        public static final Path CloseToLeft = line(
                p.of(16.000, 48.500, 0.0),
                p.of(33.157, 108.490, 0.0)
        ).constant(Math.toRadians(-180));

        public static final Path LeftToPark = line(
                p.of(33.157, 108.490, 0.0),
                p.of(17.411, 91.431, 0.0)
        ).constant(Math.toRadians(-180));
    }
}
