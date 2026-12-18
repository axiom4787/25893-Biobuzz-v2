package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingServo;


public class Blocker extends Subsystem {
    private final CachingServo blocker;

    public Blocker(Robot robot) {
        super(robot);

        blocker = context.servo("blocker");
    }

    private enum State {
        BLOCKING(0.25), UNBLOCKING(0.5);

        State(double pos) {
            this.pos = pos;
        }

        public final double pos;
    }
    private State state = State.BLOCKING;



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
    public void periodic(OpModeType opModeType) {
        blocker.setPosition(state.pos);

        context.log("Blocker - State", state);
    }
}
