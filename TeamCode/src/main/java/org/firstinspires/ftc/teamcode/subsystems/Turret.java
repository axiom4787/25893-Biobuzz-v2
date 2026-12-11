package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import android.annotation.SuppressLint;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Subsystem;
import org.firstinspires.ftc.teamcode.util.TrapezoidalMotionProfile;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;


public class Turret extends Subsystem {
    private final CachingDcMotorEx turret;

    private static double turretZeroOffsetTicks = 0;

    public static double MAX_VELOCITY_DEG_PER_SEC = 500.0;
    public static double MAX_ACCEL_DEG_PER_SEC2 = 2500.0;

    private final TrapezoidalMotionProfile profile = new TrapezoidalMotionProfile(
            Math.toRadians(MAX_VELOCITY_DEG_PER_SEC),
            Math.toRadians(MAX_ACCEL_DEG_PER_SEC2)
    );

    private double clippedTargetAngleRadians = 0;
    private double unclippedTargetAngleRadians = 0;
    private boolean canAchieveTarget = true;

    public enum State {
        DISABLED,
        AUTO_AIM,
        ZERO;
    }

    public State state = State.AUTO_AIM;

    private final Controller turnController =
            Controller.pid(0.200, 0, 0.00)
                    .plus(Controller.staticFeedforward(0.05));
    private final Controller turnControllerVelocity = Controller.proportionalFeedforward(0.075);

    private static final double CCW_LIMIT_RAD = Math.toRadians(90);
    private static final double CW_LIMIT_RAD = Math.toRadians(-145);
    private static final double ENCODER_TICKS_PER_TURRET_ROTATION;

    static {
        double TICKS_PER_MOTOR_ROTATION = 537.7; // 537.7 ticks per full drive motor rotation (312 RPM motor).
        double TICKS_PER_REV_ABSOLUTE_ENCODER_ROTATION = -8192;
        double GEAR_RATIO = 26.0 / 60.0; // Input gear teeth / output gear teeth

        ENCODER_TICKS_PER_TURRET_ROTATION = TICKS_PER_REV_ABSOLUTE_ENCODER_ROTATION / GEAR_RATIO;
        // A target angle of zero should be facing straight backwards
        // Positive should be ccw,
        // Negative should be cw
    }

    public Turret(Robot r) {
        super(r);

        turret = new CachingDcMotorEx(r.hardwareMap.get(DcMotorEx.class, "turret"));
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Don't reset the position for teleop, we want to carry over the previous position from auto
    }

    @Override
    public void resetForAutonomous() {
        resetPosition();
    }

    public void resetPosition() {
        turretZeroOffsetTicks = turret.getCurrentPosition();
        profile.reset(0, 0);
    }

    public double getClippedTargetAngleRadians() {
        return clippedTargetAngleRadians;
    }

    public double getProfiledTargetAngleRadians() {
        return profile.getPosition();
    }

    public double getProfiledTargetVelocityRadPerSec() {
        return profile.getVelocity();
    }

    public boolean canAchieveUnclippedTarget() {
        return canAchieveTarget;
    }

    public Command setState(State state) {
        return instant(() -> this.state = state);
    }

    public double getActualAngleRadians() {
        double currentTicks = getTurretTicks();
        double rotations = currentTicks / ENCODER_TICKS_PER_TURRET_ROTATION;
        return rotations * Math.PI * 2;
    }

    public double getActualVelocityRadPerSec() {
        double ticksPerSec = turret.getVelocity();
        double rotationsPerSec = ticksPerSec / ENCODER_TICKS_PER_TURRET_ROTATION;
        return rotationsPerSec * Math.PI * 2;
    }

    public double getActualVelocityDegPerSec() {
        return Math.toDegrees(getActualVelocityRadPerSec());
    }

    public double getErrorRadians() {
        return getClippedTargetAngleRadians() - getActualAngleRadians();
    }

    private double getTurretTicks() {
        return turret.getCurrentPosition() - turretZeroOffsetTicks;
    }

    @Override
    public void periodic() {
        switch (state) {
            case DISABLED:
                turret.setPower(0);
                profile.reset(getActualAngleRadians(), 0);
                return;
            case ZERO:
                unclippedTargetAngleRadians = 0;
                break;
            case AUTO_AIM:
                if (r.radar.getIsValid()) {
                    unclippedTargetAngleRadians = r.radar.getTurretAngleRad();
                } else {
                    Position turretPos = r.drivetrain.getTurretPos();
                    Position goalPose = r.drivetrain.getGoalPos();
                    double diffX = turretPos.x - goalPose.x;
                    double diffY = turretPos.y - goalPose.y;
                    double headingTowardsGoal = Math.atan2(diffY, diffX);
                    unclippedTargetAngleRadians = Angle.normalizeSigned(headingTowardsGoal - r.drivetrain.pose().heading());
                }
                break;
        }

        // Clip target to the maximum range of the turret
        double clipped = Range.clip(unclippedTargetAngleRadians, CW_LIMIT_RAD, CCW_LIMIT_RAD);
        canAchieveTarget = unclippedTargetAngleRadians == clipped;
        clippedTargetAngleRadians = clipped;

        double dtSec = r.lastLoopTimeMs / 1000.0;
        if (dtSec > 0.001) {
            profile.setConstraints(
                    Math.toRadians(MAX_VELOCITY_DEG_PER_SEC),
                    Math.toRadians(MAX_ACCEL_DEG_PER_SEC2)
            );
            profile.update(clippedTargetAngleRadians, dtSec);
        }

        double profilePosition = profile.getPosition();
        double profileVelocity = profile.getVelocity();

        double profileError = profilePosition - getActualAngleRadians();
        double power = turnController.calculate(profilePosition, profileError);

        double velocityFeedforwardPower = turnControllerVelocity.calculate(profileVelocity, 0);
        power += velocityFeedforwardPower;

        // Error is more than one degree from zero, or profiled target velocity is more than 10 deg/s from zero
        if (Math.abs(getErrorRadians()) > Math.toRadians(1) || Math.abs(profileVelocity) > Math.toRadians(10)) {
            turret.setPower(power);
        } else {
            turret.setPower(0);
        }
    }

    public void adjustZeroPosition(double offsetDegrees) {
        double ticks = ENCODER_TICKS_PER_TURRET_ROTATION * (offsetDegrees / 360);
        turretZeroOffsetTicks += ticks;
        profile.reset(getActualAngleRadians(), 0);
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void debug() {
        double targetAngleDeg = Math.toDegrees(clippedTargetAngleRadians);
        double actualAngleDeg = Math.toDegrees(getActualAngleRadians());
        double angleErrorDeg = Math.toDegrees(getErrorRadians());
        double profilePosDeg = Math.toDegrees(profile.getPosition());
        double profileVelDeg = Math.toDegrees(profile.getVelocity());

        r.telemetry.addLine("Turret:");
        r.telemetry.addData("- Angle (actual)", actualAngleDeg);
        r.telemetry.addData("- Angle (target)", targetAngleDeg);
        r.telemetry.addData("- Angle (profile pos)", profilePosDeg);
        r.telemetry.addData("- Profile vel (deg/s)", profileVelDeg);
        r.telemetry.addData("- Angle (error)", angleErrorDeg);
        r.telemetry.addData("- Turret power", turret.getPower());
        r.telemetry.addData("- Current position (ticks)", getTurretTicks());
        r.telemetry.addData("- Unclipped", Math.toDegrees(unclippedTargetAngleRadians));
        r.telemetry.addData("- State", state);
    }
}
