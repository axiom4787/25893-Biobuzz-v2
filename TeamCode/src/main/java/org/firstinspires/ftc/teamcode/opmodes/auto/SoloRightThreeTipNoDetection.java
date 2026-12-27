package org.firstinspires.ftc.teamcode.opmodes.auto;


import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.util.AutoOpMode;
import org.firstinspires.ftc.teamcode.util.RobotConstants;


@Autonomous(name = "Solo | 3-Tip | R Start | No Detection")
public class SoloRightThreeTipNoDetection extends AutoOpMode {
    @Override
    public Command auto() {
        return sequential(
                waitUntil(robot.shooter::isReady),
                robot.shootAll(),
                robot.follow(Paths.StartToGarden),
                waitMs(RobotConstants.GARDEN_INTAKE_TIME),

                robot.follow(Paths.GardenToLeftScore),

                sequential(
                        robot.shootAll(),
                        robot.follow(Paths.LeftScoreToFarFlower),
                        robot.shootAll(RobotConstants.FLOWER_INTAKE_TIME)
                ).raceWith(robot.lowerFlowerArm()),

                robot.follow(Paths.FarFlowerToPartnerPreload),

                sequential(
                        robot.follow(Paths.IntakePartnerPreload),
                        waitMs(RobotConstants.GARDEN_INTAKE_TIME)
                ).raceWith(robot.collectGround()),

                robot.follow(Paths.PartnerPreloadToRightScore),

                sequential(
                        robot.shootAll(),
                        robot.follow(Paths.RightScoreToCloseFlower),
                        robot.shootAll(RobotConstants.FLOWER_INTAKE_TIME)
                ).raceWith(robot.lowerFlowerArm()),

                robot.follow(Paths.CloseFlowerToPark),

                waitMs(1000),

                robot.disable()
        );
    }

    @Override
    public Path startPath() {
        return Paths.StartToGarden;
    }

    public static class Paths {
        private static final PoseFactory p = PoseFactory.degrees();

        public static final Path StartToGarden = line(
                p.of(25.000, 9.500, 0.0),
                p.of(10.500, 9.500, 0.0)
        ).constant(Math.toRadians(180));

        public static final Path GardenToLeftScore = curve(
                p.of(10.500, 9.500, 0.0),
                p.of(25.000, 27.500, 0.0),
                p.of(35.000, 110.000, 0.0),
                p.of(48.500, 121.789, 0.0)
        ).heading(
                Interpolator.piecewise()
                        .until(
                                0.25,
                                Interpolator.linear(Math.toRadians(-180), Math.toRadians(90))
                        )
                        .until(1, Interpolator.constant(Math.toRadians(90)))
        );

        public static final Path LeftScoreToFarFlower = line(
                p.of(48.500, 121.789, 0.0),
                p.of(48.500, 129.000, 0.0)
        ).constant(Math.toRadians(-270));

        public static final Path FarFlowerToPartnerPreload = curve(
                p.of(48.500, 129.000, 0.0),
                p.of(36.000, 113.500, 0.0),
                p.of(36.000, 71.750, 0.0),
                p.of(30.000, 65.000, 0.0)
        ).heading(
                Interpolator.piecewise()
                        .until(0.15, Interpolator.constant(Math.toRadians(-270)))
                        .until(
                                0.5,
                                Interpolator.linear(Math.toRadians(90), Math.toRadians(180))
                        )
                        .until(1, Interpolator.constant(Math.toRadians(180)))
        );

        public static final Path IntakePartnerPreload = line(
                p.of(30.000, 65.000, 0.0),
                p.of(10.500, 65.000, 0.0)
        )
                .constant(Math.toRadians(-180))
                .with(PedroConstants.foresightConfig.maxVelocityConstraint.at(16.0));

        public static final Path PartnerPreloadToRightScore = line(
                p.of(10.500, 65.000, 0.0),
                p.of(25.000, 41.540, 0.0)
        ).constant(Math.toRadians(-180));

        public static final Path RightScoreToCloseFlower = line(
                p.of(25.000, 41.540, 0.0),
                p.of(15.000, 48.500, 0.0)
        ).constant(Math.toRadians(-180));

        public static final Path CloseFlowerToPark = line(
                p.of(15.000, 48.500, 0.0),
                p.of(15.000, 93.000, 0.0)
        ).linear(Math.toRadians(-180), Math.toRadians(-90));
    }

}
