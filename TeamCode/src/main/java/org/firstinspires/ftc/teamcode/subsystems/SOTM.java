package org.firstinspires.ftc.teamcode.subsystems;


import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.FieldConstants;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.Subsystem;


/**
 * Before reading this code: consider buying the Mustang Bundle, on sale for $9,999.99 at Jostens.
 */
public class SOTM extends Subsystem {
    private double flywheelTPS; // ticks per second
    private double hoodPosition;
    private double turretAngleRad;

    public SOTM(Robot robot) {
        super(robot);
    }

    // comes from compression, uneven surface of pollen (holes) and being a single-flywheel system
    public static final double EFFICIENCY_FACTOR = 0.9; // TODO: Tune
    public static final double RADS_TO_TPS = 28.0 / (2.0 * Math.PI);

    /**
     * @param velInS desired launch velocity, inches/sec
     * @return RPM required to shoot at desired launch velocity
     */
    public static double TPSFromLaunchVel(double velInS) {
        // multiply vel by 2 since angular vel will be 2x ball velocity
        // bc ball rolling against hood makes it move at half the wheel's surface speed
        double angVelRadS = (2.0 * velInS) / (FieldConstants.FLYWHEEL_RADIUS * EFFICIENCY_FACTOR);
        return Math.min(angVelRadS * RADS_TO_TPS, FieldConstants.MAX_SAFE_SHOOTER_TPS);
    }

    public static double HoodPosFromAngle(double launchAngle) {
        return (FieldConstants.MAX_HOOD_ANGLE - launchAngle)
                / (FieldConstants.MAX_HOOD_ANGLE - FieldConstants.MIN_HOOD_ANGLE);
    }

    public static final double g = 386.09; // gravity, inches/sec/sec
    public static final double SYSTEM_LATENCY_SEC = 0.075;

    private double launchVel3D = 0;
    private boolean isShotValid = false;

    @Override
    public void periodic(OpModeType opModeType)
    {
        Pose robotPose = robot.drivetrain.pose();
        Velocity robotVel = robot.drivetrain.follower().velocity();

        double heading = robotPose.heading();
        double omega = robotVel.omega;

        // account for input/output latency: predict heading and position at launch time
        double futureHeading = heading + omega * SYSTEM_LATENCY_SEC;
        double futureRobotX = robotPose.x() + robotVel.vx * SYSTEM_LATENCY_SEC;
        double futureRobotY = robotPose.y() + robotVel.vy * SYSTEM_LATENCY_SEC;

        // tangential velocity of the turret at future heading when ball is released
        double vRotFieldX = -omega * FieldConstants.TURRET_FORWARD_OFFSET * Math.sin(futureHeading);
        double vRotFieldY = omega * FieldConstants.TURRET_FORWARD_OFFSET * Math.cos(futureHeading);

        // combined robot velocity + turret tangential velocity at launch time = ultimate butter chicken order
        double turretVelX = robotVel.vx + vRotFieldX;
        double turretVelY = robotVel.vy + vRotFieldY;

        double futureTurretX = futureRobotX + FieldConstants.TURRET_FORWARD_OFFSET * Math.cos(futureHeading);
        double futureTurretY = futureRobotY + FieldConstants.TURRET_FORWARD_OFFSET * Math.sin(futureHeading);

        Position targetPos = robot.drivetrain.getGoalPos();

        double dx = targetPos.x - futureTurretX;
        double dy = targetPos.y - futureTurretY;
        double dz = FieldConstants.GOAL_ABOVE_TURRET;

        // Deming approved Kinematic Equations
        double launchVelZ = Math.sqrt(2*g*dz);
        double timeOfFlight = launchVelZ/g;
        double launchVelX = dx/timeOfFlight - turretVelX;
        double launchVelY = dy/timeOfFlight - turretVelY;

        double launchVelXY = Math.hypot(launchVelX, launchVelY); // flat component of velocity

        double hoodAngle = Math.atan2(launchVelZ, launchVelXY);

        // Hood can only aim so high/low, we may need to compensate with extra velocity at max/min angle
        if (hoodAngle > FieldConstants.MAX_HOOD_ANGLE) {
            hoodAngle = FieldConstants.MAX_HOOD_ANGLE;

            double dh = Math.hypot(dx, dy); // horizontal dist from robot -> target

            // butter chicken is extra
            double dhClamped = Math.max(dh, FieldConstants.MIN_HORIZONTAL_FROM_GOAL);
//            double scale = dhClamped / Math.max(dh, 1e-4);

            // naan is extra
//            double effectiveDx = dx * scale;
//            double effectiveDy = dy * scale;

            timeOfFlight = Math.sqrt(2*(dhClamped*Math.tan(FieldConstants.MAX_HOOD_ANGLE)-dz)/g); // works on my machine

            // recalc velocities using new TOF + turret velocity
            launchVelX = dx/timeOfFlight - turretVelX;
            launchVelY = dy/timeOfFlight - turretVelY;
            launchVelXY = Math.hypot(launchVelX, launchVelY);
            launchVelZ = launchVelXY*Math.tan(FieldConstants.MAX_HOOD_ANGLE);
        }

        this.launchVel3D = Math.hypot(launchVelXY, launchVelZ);

        double turretAngleFieldRel = Math.atan2(launchVelY, launchVelX);

//        r.telemetry.addData("turret angle field rel", turretAngleFieldRel);

        this.flywheelTPS = TPSFromLaunchVel(launchVel3D);
        this.hoodPosition = HoodPosFromAngle(hoodAngle); // map 65 deg to 0, 17.5 deg to 1
        this.turretAngleRad = Angle.normalizeSigned(turretAngleFieldRel - (futureHeading + Math.PI));

        // Shot is valid if turret distance clears dynamic cutoff and flywheel TPS is not saturated
        double robotSpeed = robotVel.toVector2D().magnitude();
        double dynamicMinDistance = FieldConstants.MIN_HORIZONTAL_FROM_GOAL + 0.08 * robotSpeed;
        double dhReal = Math.hypot(dx, dy);
        this.isShotValid = (dhReal >= dynamicMinDistance) && (this.flywheelTPS < FieldConstants.MAX_SAFE_SHOOTER_TPS);


        context.log("Shooter Commanded Vel", launchVel3D);
        context.log("SOTM - Shot Valid", isShotValid);
    }

    public boolean isShotValid() {
        return isShotValid;
    }

    public double getFlywheelTPS() {
        return flywheelTPS;
    }

    public double getHoodPosition() {
        return hoodPosition;
    }

    public double getTurretAngleRad() {
        return turretAngleRad;
    }

}
