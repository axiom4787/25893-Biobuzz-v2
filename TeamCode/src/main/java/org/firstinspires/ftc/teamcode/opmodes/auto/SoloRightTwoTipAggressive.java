package org.firstinspires.ftc.teamcode.opmodes.auto;


import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.RobotConstants;


@Disabled // Run SoloRightTwoTipCareful
@Autonomous(name = "Solo | 2-Tip | R Start | Aggressive", preselectTeleOp = "Teleop")
public class SoloRightTwoTipAggressive extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Robot robot = new Robot(this);

        waitForStart();

        robot.resetForAutonomous();
        robot.start();

        robot.shooter.state = Shooter.State.AUTO_VELOCITY_REGRESSION;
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
                        waitMs(800),

                        robot.follow(Paths.LeftToFar.with(PedroConstants.foresightConfig.maxPathSpeed.at(0.5))),

                        robot.shootAll(RobotConstants.FLOWER_INTAKE_TIME),

                        robot.follow(Paths.FarToPark)
                ).raceWith( // ...while the flower arm is down
                        robot.lowerFlowerArm()
                ),

                robot.disable()
        ));

        while (opModeIsActive()) {
            robot.periodic();
            robot.debug();
        }
    }

    public static class Paths {
        private static final PoseFactory p = PoseFactory.degrees();

        public static Path StartToGarden = line(
                p.of(25.000, 9.500, 0.0),
                p.of(10.500, 9.500, 0.0)
        ).constant(Math.toRadians(180));

        public static Path GardenToLeft = curve(
                p.of(10.500, 9.500, 0.0),
                p.of(31.900, 113.979, 0.0),
                p.of(48.500, 121.299, 0.0)
        ).linear(Math.toRadians(180), Math.toRadians(90));

        public static Path LeftToFar = line(
                p.of(48.500, 121.299, 0.0),
                p.of(48.500, 127.000, 0.0)
        ).constant(Math.toRadians(90));

        public static Path FarToPark = curve(
                p.of(48.500, 127.000, 0.0),
                p.of(39.367, 96.437, 0.0),
                p.of(17.457, 92.012, 0.0)
        ).constant(Math.toRadians(90));
    }
}
