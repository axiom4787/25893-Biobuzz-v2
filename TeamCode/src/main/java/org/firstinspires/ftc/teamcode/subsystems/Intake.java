package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotor;


public class Intake extends Subsystem {
    private final CachingDcMotor intake;

    private enum State {
        IN(1), OUT(-1), IDLE(0), SLOW(0.85);

        State(double power) {
            this.power = power;
        }

        private final double power;
    }
    private State state = State.IDLE;

    public Intake(Robot r) {
        super(r);

        intake = new CachingDcMotor(r.hardwareMap.get(DcMotor.class, "intake"));
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public Command in() {
        return instant(() -> state = State.IN);
    }

    public Command out() {
        return instant(() -> state = State.OUT);
    }

    public Command idle() {
        return instant(() -> state = State.IDLE);
    }

    public Command slow() {
        return instant(() -> state = State.SLOW);
    }

    @Override
    public void periodic() {
        intake.setPower(state.power);
    }

    @Override
    public void debug() {
        r.telemetry.addData("Intake - State", state);
    }
}
