package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotor;


public class Transfer extends Subsystem {
    private final CachingDcMotor transfer;

    private enum State {
        IN(0.8), OUT(-1), IDLE(0), SLOW(0.7);

        State(double power) {
            this.power = power;
        }

        private final double power;
    }
    private State state = State.IDLE;

    public Transfer(Robot robot) {
        super(robot);

        transfer = context.motor("transfer");
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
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
    public void periodic(OpModeType opModeType) {
        transfer.setPower(state.power);

        context.log("Transfer - State", state);
    }
}
