package org.firstinspires.ftc.teamcode.subsystems;


import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.onbotjava.handlers.file.TemplateFile.OpModeType;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingServo;


public class FlowerDescorer extends Subsystem {
    private final CachingServo left, right;

    private enum State {
        STOWED(0.0), DEPLOYED(0.475);

        State(double pos) {
            this.pos = pos;
        }

        final double pos;
    }
    private State state = State.STOWED;

    public FlowerDescorer(Robot robot) {
        super(robot);

        left = context.servo("leftFlower");
        right = context.servo("rightFlower");
        right.setDirection(Servo.Direction.REVERSE);
    }

    public Command stow() {
        return instant(() -> state = State.STOWED);
    }

    public Command deploy() {
        return instant(() -> state = State.DEPLOYED);
    }

    public boolean isDeployed() {
        return state == State.DEPLOYED;
    }

    @Override
    public void periodic(OpModeType opModeType) {
        left.setPosition(state.pos);
        right.setPosition(state.pos);

        context.log("Flower Descorer - State", state);
    }
}
