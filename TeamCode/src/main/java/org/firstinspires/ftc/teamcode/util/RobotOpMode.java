package org.firstinspires.ftc.teamcode.util;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;


public abstract class RobotOpMode extends OpMode {
    public Robot robot;

    public abstract OpModeType opModeType();

    public boolean useBlaze() { return false; }

    @Override
    public void init() {
        robot = new Robot(this, useBlaze());
        robot.opModeType = opModeType();
        robot.init();
    }

    @Override
    public final void init_loop() {
        robot.initPeriodic();
        initPeriodic();
    }
    public void initPeriodic() {}

    @Override
    public void start() {
        robot.start();
    }

    @Override
    public final void loop() {
        robot.periodic();
        periodic();
    }
    public void periodic() {};

    @Override
    public void stop() {
        robot.stop();
    }
}
