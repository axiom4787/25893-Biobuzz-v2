package org.firstinspires.ftc.teamcode.util;


import org.firstinspires.ftc.teamcode.Robot;


public class Subsystem {
    protected final Context context;
    protected final Robot robot;

    public Subsystem(Robot robot) {
        this.robot = robot;
        this.context = robot.context;
    }

    public void init() {}

    /// Called periodically during init
    public void initPeriodic() {}

    /// Called when start is pressed
    public void start() {}

    /// Called periodically after start
    public void periodic() {}

    /// Called once when an opmode stops
    public void stop() {}

    /// When new data is available from the control hub. This only runs if blaze
    /// is enabled. Subsystems should make sure that they function without blaze
    public void onNewCtrlHubBulkData() {}

    /// When new pinpoint data is available. This only runs if blaze is enabled.
    /// Subsystems should make sure that they function without blaze.
    public void onNewPinpointData() {}
}
