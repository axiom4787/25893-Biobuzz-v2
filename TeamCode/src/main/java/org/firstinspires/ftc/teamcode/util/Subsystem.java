package org.firstinspires.ftc.teamcode.util;


import org.firstinspires.ftc.teamcode.Robot;


public class Subsystem {
    protected final Context context;
    protected final Robot robot;

    public Subsystem(Robot robot) {
        this.robot = robot;
        this.context = robot.context;
    }

    public void initPeriodic() {}
    public void start() {}
    public void periodic() {}
    public void stop() {}

    public void autoInit() {}
    public void autoInitPeriodic() {}
    public void autoStart() {}
    public void autoPeriodic() {}
    public void autoStop() {}

    public void teleopInit() {}
    public void teleopInitPeriodic() {}
    public void teleopStart() {}
    public void teleopPeriodic() {}
    public void teleopStop() {}
}
