package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.CachingVoltageSensor;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;


public class Shooter extends Subsystem {
    private final CachingDcMotorEx shooter;
    private final CachingVoltageSensor voltageSensor;

    private double targetVelocity = 0;

    private final Controller velocityController = Controller.sum(
            Controller.staticFeedforward(0.02),
            Controller.proportionalFeedforward(0.00047),
            Controller.pid(0.005, 0, 0.0)
    );

    private static final double VOLTAGE_WHEN_TUNED = 13.6;

    public enum State {
        AUTO_VELOCITY,
        FIXED_VELOCITY,
        DISABLED,
        TUNING,
    }
    public State state = State.AUTO_VELOCITY;

    public Shooter(Robot robot) {
        super(robot);

        shooter = context.motorEx("shooter");
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        voltageSensor = new CachingVoltageSensor(context.hardwareMap());
    }

    public Command setState(State state) {
        return instant(() -> this.state = state);
    }

    public boolean isReady() {
        return getVelocityError() < 40;
    }

    public double getActualVelocity() {
        return shooter.getVelocity();
    }

    public double getVelocityError() {
        return targetVelocity - getActualVelocity();
    }

    private double getVelocityForDistance(double dist) {
        double slope = (1160 - 1040.0) / (60 - 35);
        double t = 0;
        if (dist <= 35) {
            t = 1040;
        } else if (dist >= 60) {
            t = 1160;
        } else {
            t = slope * (dist - 35) + 1040;
        }

        return t;
    }

    @Override
    @SuppressWarnings("DefaultLocale")
    public void periodic(OpModeType opModeType) {
        switch (state) {
            case DISABLED:
                shooter.setPower(0);
                return;
            case FIXED_VELOCITY:
                targetVelocity = 1040;
                break;
            case AUTO_VELOCITY:
                if (robot.radar.getIsValid()) {
                    targetVelocity = robot.radar.getFlywheelTPS();
                } else {
                    double dist = robot.drivetrain.getDistanceToGoal();
                    targetVelocity = getVelocityForDistance(dist);
                }
                break;
            case TUNING:
                if (robot.gamepad.dpadUpWasPressed()) {
                    targetVelocity += 20;
                } else if (robot.gamepad.dpadDownWasPressed()) {
                    targetVelocity -= 20;
                } else if (robot.gamepad.dpadLeftWasPressed()) {
                    targetVelocity -= 200;
                } else if (robot.gamepad.dpadRightWasPressed()) {
                    targetVelocity += 200;
                } else if (robot.gamepad.y) {
                    targetVelocity = 0;
                }
                break;
        }

        double velocityError = getVelocityError();
        double power = velocityController.calculate(targetVelocity, velocityError);

        double currentVoltage = voltageSensor.getVoltage();

        power = power * (VOLTAGE_WHEN_TUNED / currentVoltage);

        if (Double.isFinite(power)) {
            shooter.setPower(power > 0 ? power : 0);
        } else {
            context.log("shooter bad :(", power);
        }


        context.log("Shooter");
        context.log("- Actual Velocity", (int) getActualVelocity());
        context.log("- Target Velocity", (int) targetVelocity);
        context.log("- Regression Velocity", (int) getVelocityForDistance(robot.drivetrain.getDistanceToGoal()));
        context.log("- Velocity Error", (int) getVelocityError());
    }
}
