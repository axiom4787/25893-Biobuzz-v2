package org.firstinspires.ftc.teamcode.opmodes.auto;


import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.SimpleAutoOpMode;


@Autonomous(name = "Park only | L Start", preselectTeleOp = "Teleop")
public class LeftNoTipPark extends SimpleAutoOpMode {
    public Command auto() {
        return sequential(
                robot.follow(Paths.StartToPark),

                waitMs(1000),

                robot.disable()
        );
    }

    public Path startPath() {
        return Paths.StartToPark;
    }

    @Override
    public void start() {
        super.start();

        robot.turret.state = Turret.State.DISABLED;
        robot.shooter.state = Shooter.State.DISABLED;
    }

    public static class Paths {
        private static final PoseFactory p = PoseFactory.degrees();
        public static final Path StartToPark = line(
                p.of(17.500, 134.500, 0.0),
                p.of(15.080, 123.457, 0.0)
        ).constant(Math.toRadians(0));
    }
}
