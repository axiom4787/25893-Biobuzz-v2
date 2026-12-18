package org.firstinspires.ftc.teamcode.util;


import org.firstinspires.ftc.teamcode.Robot;


public class Subsystem {
    protected final Context context;
    protected final Robot robot;

    public Subsystem(Robot robot) {
        this.robot = robot;
        this.context = robot.context;
    }

    public void init(OpModeType opModeType) {}

    /// Called periodically during init
    public void initPeriodic(OpModeType opModeType) {}

    /// Called when start is pressed
    public void start(OpModeType opModeType) {}

    /// Called periodically after start
    public void periodic(OpModeType opModeType) {}

    /// Called once when an opmode stops
    public void stop(OpModeType opModeType) {}
}
