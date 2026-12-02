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
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;


public class Shooter extends Subsystem {
    private final CachingDcMotorEx shooter;
    private VoltageSensor voltageSensor;
    private double targetVelocity = 0;

    private final Controller velocityController = Controller.sum(
            Controller.staticFeedforward(0.02),
            Controller.proportionalFeedforward(0.00047),
            Controller.pid(0.005, 0, 0.0)
    );

    private static final double VOLTAGE_WHEN_TUNED = 13.6;
    private static final double DEFAULT_VOLTAGE = 12.5;
    private boolean voltageSensorInitialized = false;

    public enum State {
        AUTO_VELOCITY_REGRESSION,
        AUTO_VELOCITY_SOTM,
        FIXED_VELOCITY,
        DISABLED,
        TUNING,
    }
    public State state = State.AUTO_VELOCITY_REGRESSION;

    public Shooter(Robot r) {
        super(r);

        shooter = new CachingDcMotorEx(r.hardwareMap.get(DcMotorEx.class, "shooter"));
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        initVoltageSensor(); // TODO: move this call to optimal location in robot init
    }

    public void initVoltageSensor() {
        for (VoltageSensor v : r.hardwareMap.voltageSensor) {
            try {
                if (v.getVoltage() > 0.0) {
                    voltageSensor = v;
                    voltageSensorInitialized = true;
                    break;
                }
            } catch (Exception ignored) {}
        }
    }

    public Command setState(State state) {
        return instant(() -> this.state = state);
    }

    public boolean isReady() {
        return getVelocityError() < 150;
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
                if (r.drivetrain.isInScoringZone()) {
                    targetVelocity = r.sotm.getFlywheelTPS();
                    break;
                }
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

        double currentVoltage = DEFAULT_VOLTAGE;
        if (voltageSensorInitialized) {
            try {
                double sensorVoltage = voltageSensor.getVoltage();
                if (sensorVoltage > 0)
                    currentVoltage = sensorVoltage;
            } catch (Exception ignored) {}
        }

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
        r.telemetry.addData("- Velocity Error", (int) getVelocityError());
    }
}
