package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import android.annotation.SuppressLint;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.CachingVoltageSensor;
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
        AUTO_VELOCITY_REGRESSION,
        AUTO_VELOCITY_SOTM,
        FIXED_VELOCITY,
        DISABLED,
        TUNING,
    }
    public State state = State.AUTO_VELOCITY_SOTM;

    public Shooter(Robot r) {
        super(r);

        shooter = new CachingDcMotorEx(r.hardwareMap.get(DcMotorEx.class, "shooter"));
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        voltageSensor = new CachingVoltageSensor(r.hardwareMap);
    }

    public Command setState(State state) {
        return instant(() -> this.state = state);
    }

    public boolean isReady() {
        if (state == State.AUTO_VELOCITY_SOTM && !r.sotm.isShotValid()) {
            return false;
        }
        return getVelocityError() < 100;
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
    public void periodic() {
        switch (state) {
            case DISABLED:
                shooter.setPower(0);
                return;
            case FIXED_VELOCITY:
                targetVelocity = 1040;
                break;
            case AUTO_VELOCITY_SOTM:
                targetVelocity = r.sotm.getFlywheelTPS();
                break;
            case AUTO_VELOCITY_REGRESSION:
                double dist = r.drivetrain.getDistanceToGoal();
                targetVelocity = getVelocityForDistance(dist);
                break;
            case TUNING:
                if (r.gamepad.dpadUpWasPressed()) {
                    targetVelocity += 20;
                } else if (r.gamepad.dpadDownWasPressed()) {
                    targetVelocity -= 20;
                } else if (r.gamepad.dpadLeftWasPressed()) {
                    targetVelocity -= 200;
                } else if (r.gamepad.dpadRightWasPressed()) {
                    targetVelocity += 200;
                } else if (r.gamepad.y) {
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
            r.telemetry.addData("shooter bad :(", power);
        }
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void debug() {
        r.telemetry.addLine("Shooter");
        r.telemetry.addData("- Actual Velocity", (int) getActualVelocity());
        r.telemetry.addData("- Target Velocity", (int) targetVelocity);
        r.telemetry.addData("- Regression Velocity",
                (int) getVelocityForDistance(r.drivetrain.getDistanceToGoal()));
        r.telemetry.addData("- Velocity Error", (int) getVelocityError());
    }
}
