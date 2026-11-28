package org.firstinspires.ftc.teamcode.subsystems;


import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.LayerHeight;

import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Subsystem;


public class Lights extends Subsystem {
    private final GoBildaPrismDriver lights;

    private State state = State.OFF;

    private enum State {
        AIM_BAR_FULL(12),
        AIM_BAR_10(10),
        AIM_BAR_8(8),
        AIM_BAR_6(6),
        AIM_BAR_4(4),
        AIM_BAR_2(2),
        AIM_BAR_EMPTY(0),
        OUTSIDE_LAUNCH_ZONE,
        OUTSIDE_TURRET_RANGE,
        SHOOTING,
        OFF;

        State(int aimBarWidth) {
            this.aimBarWidth = aimBarWidth;
        }
        State() {}

        int aimBarWidth = -1;
    }

    private static final PrismAnimations.Solid RED_BACKGROUND = new PrismAnimations.Solid(Color.RED);
    private static final PrismAnimations.Blink PURPLE_BLINK = new PrismAnimations.Blink(Color.PURPLE, Color.TRANSPARENT);
    private static final PrismAnimations.Solid SOLID_YELLOW = new PrismAnimations.Solid(Color.YELLOW);
    private static final PrismAnimations.Rainbow RAINBOW = new PrismAnimations.Rainbow();

    static {
        RED_BACKGROUND.setIndexes(0, 23);
        PURPLE_BLINK.setIndexes(0, 23);
        SOLID_YELLOW.setIndexes(0, 23);
        RAINBOW.setIndexes(0, 23);
    }


    public Lights(Robot r) {
        super(r);

        lights = r.hardwareMap.get(GoBildaPrismDriver.class, "lights");
        lights.setStripLength(24);

        state = State.AIM_BAR_EMPTY;
    }

    private PrismAnimations.Solid greenBar(int width, int offset) {
        PrismAnimations.Solid greenBar = new PrismAnimations.Solid(Color.GREEN);

        int startIndex = (12 - width) / 2;
        int stopIndex = startIndex + width - 1;

        greenBar.setIndexes(startIndex + offset, stopIndex + offset);
        greenBar.setBrightness(50);

        return greenBar;
    }

    @Override
    public void periodic() {
        State lastState = state;

        double turretErrDeg = Math.toDegrees(Math.abs(r.turret.getErrorRadians()));
        if (!r.drivetrain.isInScoringZone()) {
            state = State.OUTSIDE_LAUNCH_ZONE;
        } else if (!r.blocker.isBlocking()) {
            state = State.SHOOTING;
        } else if (!r.turret.canAchieveUnclippedTarget()) {
            state = State.OUTSIDE_TURRET_RANGE;
        } else if (turretErrDeg <= 1) {
            state = State.AIM_BAR_FULL;
        } else if (turretErrDeg <= 2) {
            state = State.AIM_BAR_10;
        } else if (turretErrDeg <= 4) {
            state = State.AIM_BAR_8;
        } else if (turretErrDeg <= 8) {
            state = State.AIM_BAR_6;
        } else if (turretErrDeg <= 12) {
            state = State.AIM_BAR_4;
        } else if (turretErrDeg <= 20) {
            state = State.AIM_BAR_2;
        } else {
            state = State.AIM_BAR_EMPTY;
        }

        // Don't update the lights if the state is the same as before
        if (state == lastState) return;

        lights.clearAllAnimations();

        switch (state) {
            case OFF: break;
            case SHOOTING:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, RAINBOW);
                break;

            case OUTSIDE_LAUNCH_ZONE:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, SOLID_YELLOW);
                break;

            case OUTSIDE_TURRET_RANGE:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, PURPLE_BLINK);
                break;

            case AIM_BAR_EMPTY:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_0, RED_BACKGROUND);
            case AIM_BAR_2:
            case AIM_BAR_4:
            case AIM_BAR_6:
            case AIM_BAR_8:
            case AIM_BAR_10:
            case AIM_BAR_FULL:
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_1, greenBar(state.aimBarWidth, 0));
                lights.insertAndUpdateAnimation(LayerHeight.LAYER_2, greenBar(state.aimBarWidth, 12));
                break;
        }
    }

    @Override
    public void debug() {
        r.telemetry.addData("Lights - State", state);
    }
}
