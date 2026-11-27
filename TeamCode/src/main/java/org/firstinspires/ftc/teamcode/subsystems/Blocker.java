package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingServo;


public class Blocker extends Subsystem {
    private final CachingServo blocker;

    private enum State {
        BLOCKING(0.25), UNBLOCKING(0.5);

        State(double pos) {
            this.pos = pos;
        }

        public final double pos;
    }
    private State state = State.BLOCKING;

    public Blocker(Robot r) {
        super(r);

        blocker = new CachingServo(r.hardwareMap.get(Servo.class, "blocker"));
    }

    public Command block() {
        return instant(() -> state = State.BLOCKING);
    }

    public Command unblock() {
        return instant(() -> state = State.UNBLOCKING);
    }

    public boolean isBlocking() {
        return state == State.BLOCKING;
    }

    @Override
    public void periodic() {
        blocker.setPosition(state.pos);
    }

    @Override
    public void debug() {
        r.telemetry.addData("Blocker - State", isBlocking() ? "Blocking" : "Not blocking");
    }
}
