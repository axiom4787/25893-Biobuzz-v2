package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import android.annotation.SuppressLint;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotor;


public class Turret extends Subsystem {
    private final CachingDcMotor turret;

    private double clippedTargetAngleRadians = 0;
    private double unclippedTargetAngleRadians = 0;
    private boolean canAchieveTarget = true;

    public enum State {
        DISABLED,
        AUTO_AIM,
        AUTO_AIM_WITH_SOTM,
        ZERO;
    }
    public State state = State.AUTO_AIM;

    private final Controller turnController =
            Controller.pid(0.6, 0, 0)
                    .plus(Controller.staticFeedforward(0.10));
    private final Controller turnControllerVelocity = Controller.proportionalFeedforward(0.10);

    private static final double CCW_LIMIT_RAD = Math.toRadians(90);
    private static final double CW_LIMIT_RAD = Math.toRadians(-145);
    private static final double MOTOR_TICKS_PER_TURRET_ROTATION;

    static {
        double TICKS_PER_MOTOR_ROTATION = 537.7; // 537.7 ticks per full drive motor rotation (312 RPM motor).
        double TICKS_PER_REV_ABSOLUTE_ENCODER_ROTATION = -8192;
        double GEAR_RATIO = 26.0 / 60.0; // Input gear teeth / output gear teeth

        MOTOR_TICKS_PER_TURRET_ROTATION = TICKS_PER_REV_ABSOLUTE_ENCODER_ROTATION / GEAR_RATIO;
        // A target angle of zero should be facing straight backwards
        // Positive should be ccw,
        // Negative should be cw
    }

    public Turret(Robot r) {
        super(r);

        turret = new CachingDcMotor(r.hardwareMap.get(DcMotor.class, "turret"));
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Don't reset the position for teleop, we want to carry over the previous position from auto
    }

    @Override
    public void resetForAutonomous() {
        resetPosition();
    }

    public void resetPosition() {
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public double getClippedTargetAngleRadians() {
        return clippedTargetAngleRadians;
    }

    public boolean canAchieveUnclippedTarget() {
        return canAchieveTarget;
    }

    public Command setState(State state) { return instant(() -> this.state = state ); }

    public double getActualAngleRadians() {
        double currentTicks = turret.getCurrentPosition();
        double rotations = currentTicks / MOTOR_TICKS_PER_TURRET_ROTATION;
        return rotations * Math.PI * 2;
    }

    public double getErrorRadians() {
        return getClippedTargetAngleRadians() - getActualAngleRadians();
    }

    @Override
    public void periodic() {
        double lastClippedTargetAngleRadians = clippedTargetAngleRadians;

        switch (state) {
            case DISABLED:
                turret.setPower(0);
                return;
            case ZERO:
                unclippedTargetAngleRadians = 0;
                break;
            case AUTO_AIM_WITH_SOTM:
                if (r.drivetrain.isInScoringZone()) {
                    unclippedTargetAngleRadians = Angle.normalizeSigned(r.sotm.getTurretAngleRad());
                    break;
                }
            case AUTO_AIM:
                Pose robotPose = r.drivetrain.pose();
                double robotHeading = robotPose.heading();
                double robotX = robotPose.x();
                double robotY = robotPose.y();

                // Get turret in field space using the robot's pose and how far behind the center of the robot the turret is
                double turretOffset = 0.762;
                double turretX = robotX - turretOffset * Math.cos(robotHeading);
                double turretY = robotY - turretOffset * Math.sin(robotHeading);

                // Get the heading towards the goal using trig
                Position goalPose = r.drivetrain.getGoalPos();
                double diffX = turretX - goalPose.x;
                double diffY = turretY - goalPose.y;
                double headingTowardsGoal = Math.atan2(diffY, diffX);

                unclippedTargetAngleRadians = Angle.normalizeSigned(headingTowardsGoal - robotHeading);
                break;
        }

        // Clip target to the maximum range of the turret
        double clipped = Range.clip(unclippedTargetAngleRadians, CW_LIMIT_RAD, CCW_LIMIT_RAD);
        canAchieveTarget = unclippedTargetAngleRadians == clipped;
        clippedTargetAngleRadians = clipped;
        double power = turnController.calculate(getClippedTargetAngleRadians(), getErrorRadians());

        double dtSec = r.lastLoopTimeMs / 1000;
        if (r.lastLoopTimeMs > 0.01) {
            // How fast the setpoint (clippedTargetAngleRadians) is changing, radians per second
            double deltaAngle = Angle.normalizeSigned(clippedTargetAngleRadians - lastClippedTargetAngleRadians);
            double targetVelocity = deltaAngle / dtSec;

            double velocityFeedforwardPower = turnControllerVelocity.calculate(targetVelocity, 0);
            power += velocityFeedforwardPower;
        }

        if (Math.abs(getErrorRadians()) < Math.toRadians(0.75)) {
        } else {
            turret.setPower(power);
        }
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void debug() {
        double targetAngleDeg = Math.toDegrees(clippedTargetAngleRadians);
        double actualAngleDeg = Math.toDegrees(getActualAngleRadians());
        double angleErrorDeg = Math.toDegrees(getErrorRadians());

        r.telemetry.addLine("Turret:");
        r.telemetry.addData("- Angle", String.format("Actual=%3.2f°, Target=%3.2f°, Error=%3.2f°", actualAngleDeg, targetAngleDeg, angleErrorDeg));
        r.telemetry.addData("- Turret power", turret.getPower());
        r.telemetry.addData("- Current position (ticks)", turret.getCurrentPosition());
        r.telemetry.addData("- Unclipped", Math.toDegrees(unclippedTargetAngleRadians));
        r.telemetry.addData("- State", state);
    }
}
