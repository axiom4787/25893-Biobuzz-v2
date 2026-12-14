package org.firstinspires.ftc.teamcode.util;


import org.firstinspires.ftc.teamcode.Robot;


public class Subsystem {
    protected final Context context;
    protected final Robot robot;

    /// Functionally the init() method: Called when an opmode is initialized
    public Subsystem(Robot robot) {
        this.robot = robot;
        this.context = robot.context;
    }

    /// Called periodically during init
    public void initPeriodic() {}

    /// Called when start is pressed
    public void start() {}

    /// Called periodically after start
    public void periodic() {}

    /// Called once when an opmode stops
    public void stop() {}

    /// Called when an auto opmode is initalized
    public void autoInit() {}

    /// Called periodically during init in an auto opmode
    public void autoInitPeriodic() {}

    /// Called when start is pressed in an auto opmode
    public void autoStart() {}

    /// Called periodically after start in an auto opmode
    public void autoPeriodic() {}

    /// Called once when an auto opmode stops
    public void autoStop() {}

    /// Called periodically during init in a teleop opmode
    public void teleopInit() {}

    /// Called periodically during init in a teleop opmode
    public void teleopPeriodic() {}

    /// Called when start is pressed in a teleop opmode
    public void teleopInitPeriodic() {}

    /// Called periodically after start in a teleop opmode
    public void teleopStart() {}

    /// Called once when a teleop opmode stops
    public void teleopStop() {}
}
