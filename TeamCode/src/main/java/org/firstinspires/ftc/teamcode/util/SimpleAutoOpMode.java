package org.firstinspires.ftc.teamcode.util;


import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;


public abstract class SimpleAutoOpMode extends RobotOpMode {
    public Robot robot;

    @Override
    public final OpModeType opModeType() {
        return OpModeType.AUTO;
    }

    @Override
    public void start() {
        super.start();

        robot.drivetrain.setPose(startPath().get(0));
        Scheduler.schedule(auto());
    }

    public abstract Command auto();

    public abstract Path startPath();
}
