package org.firstinspires.ftc.teamcode.opmodes.auto;


import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.SimpleAutoOpMode;


@Autonomous(name = "Solo | 2-Tip | R Start | Careful", preselectTeleOp = "Teleop")
public class SoloRightTwoTipCarefulV2 extends SimpleAutoOpMode {
    @Override
    public Path startPath() {
        return Paths.StartToGarden;
    }

    @Override
    public Command auto() {
        return sequential(
                waitUntil(robot.shooter::isReady),
                robot.shootAllSlow(),

                sequential(
                        robot.follow(Paths.StartToGarden),
                        waitMs(RobotConstants.GARDEN_INTAKE_TIME)
                ).raceWith(
                        robot.collectGround()
                ),

                robot.follow(Paths.GardenToLeft),
                robot.shootAll(),

                sequential(
                        robot.follow(Paths.LeftToFar.with(PedroConstants.foresightConfig.brakeAtEnd.at(false))).raceWith(waitMs(4500)),

                        robot.collectGround()
                                .raceWith(waitMs(RobotConstants.FLOWER_INTAKE_TIME)),

                        robot.follow(Paths.FarToLeft).raceWith(waitMs(4300)),

                        robot.shootAll(),

                        robot.follow(Paths.LeftToClose.with(PedroConstants.foresightConfig.brakeAtEnd.at(false))).raceWith(waitMs(5000)),

                        robot.collectGround()
                                .raceWith(waitMs(RobotConstants.FLOWER_INTAKE_TIME)),

                        robot.follow(Paths.CloseToLeft).raceWith(waitMs(4000))
                )
                        .raceWith(robot.lowerFlowerArm()),

                robot.shootAll(),

                robot.follow(Paths.LeftToPark),

                waitMs(1000),

                robot.disable()
        );
    }

    @Override
    public void onStart() {
        robot.shooter.state = Shooter.State.AUTO_VELOCITY;
        robot.turret.state = Turret.State.AUTO_AIM;
    }

    public static class Paths {
        private static final PoseFactory p = PoseFactory.degrees();

        public static final Path StartToGarden = line(
                p.of(25.000, 9.500, 0.0),
                p.of(11.000, 9.500, 0.0)
        ).constant(Math.toRadians(180));

        public static final Path GardenToLeft = line(
                p.of(11.000, 9.500, 0.0),
                p.of(33.000, 108.160, 0.0)
        ).linear(Math.toRadians(-180), Math.toRadians(90));

        public static final Path LeftToFar = curve(
                p.of(33.000, 108.160, 0.0),
                p.of(48.5, 104.000, 0.0),
                p.of(48.500, 128.000, 0.0)
        ).constant(Math.toRadians(-270));

        public static final Path FarToLeft = curve(
                p.of(48.500, 128.000, 0.0),
                p.of(48.5, 113, 0),
                p.of(33.000, 108.160, 0.0)
        ).linear(Math.toRadians(-270), Math.toRadians(180));

        public static final Path LeftToClose = curve(
                p.of(33.000, 108.160, 0.0),
                p.of(33.000, 82.000, 0.0),
                p.of(42.500, 48.500, 0.0),
                p.of(15.500, 48.500, 0.0)
        ).constant(Math.toRadians(-180));

        public static final Path CloseToLeft = curve(
                p.of(15.500, 48.500, 0.0),
                p.of(29, 48.5, 0),
                p.of(33.000, 108.160, 0.0)
        ).constant(Math.toRadians(-180));

        public static final Path LeftToPark = line(
                p.of(33.000, 108.160, 0.0),
                p.of(16.000, 92.000, 0.0)
        ).constant(Math.toRadians(-180));
    }
}
