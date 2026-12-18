package org.firstinspires.ftc.teamcode.subsystems;


import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.LayerHeight;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.Subsystem;


public class Lights extends Subsystem {
    private final GoBildaPrismDriver lights;

    public enum State {
        OFF,
        READY,
        GETTING_THERE,
        UNABLE_TO_SCORE,
        ZEROING,
    }
    public State state = State.READY;

    private static final PrismAnimations.Solid SOLID_RED = new PrismAnimations.Solid(Color.RED);
    private static final PrismAnimations.Solid SOLID_YELLOW = new PrismAnimations.Solid(Color.YELLOW);
    private static final PrismAnimations.Solid SOLID_GREEN = new PrismAnimations.Solid(Color.GREEN);
    private static final PrismAnimations.Solid SOLID_BLUE = new PrismAnimations.Solid(Color.BLUE);

    static {
        SOLID_RED.setIndexes(0, 23);
        SOLID_YELLOW.setIndexes(0, 23);
        SOLID_GREEN.setIndexes(0, 23);
        SOLID_BLUE.setIndexes(0, 23);
    }


    public Lights(Robot robot) {
        super(robot);

        lights = context.hardwareMap().get(GoBildaPrismDriver.class, "lights");
        lights.setStripLength(24);
    }

    @Override
    @SuppressWarnings("StatementWithEmptyBody")
    public void periodic(OpModeType opModeType) {
        State lastState = state;

        double turretErrDeg = Math.toDegrees(Math.abs(robot.turret.getErrorRadians()));

        if (state == State.OFF) {
            // Don't do any checking if lights are supposed to be off
        } else if (robot.turret.state == Turret.State.ZERO) {
            state = State.ZEROING;

        } else if (!robot.drivetrain.isInScoringZone()) {
            state = State.UNABLE_TO_SCORE;

        } else if (!robot.turret.canAchieveUnclippedTarget()) {
            state = State.UNABLE_TO_SCORE;

        } else if (!robot.shooter.isReady()) {
            state = State.GETTING_THERE;

        } else if (turretErrDeg > 8) {
            state = State.GETTING_THERE;

        } else {
            state = State.READY;
        }

        // Don't update the lights if the state is the same as before
        if (state == lastState) return;

        lights.clearAllAnimations();

        switch (state) {
            case OFF: break;

            case READY:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, SOLID_GREEN);
                break;

            case GETTING_THERE:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, SOLID_YELLOW);
                break;

            case UNABLE_TO_SCORE:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, SOLID_RED);
                break;

            case ZEROING:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, SOLID_BLUE);
                break;
        }

        context.log("Lights - State", state);
    }
}
