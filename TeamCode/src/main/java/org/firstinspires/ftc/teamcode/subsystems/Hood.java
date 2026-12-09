package org.firstinspires.ftc.teamcode.subsystems;


import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import dev.frozenmilk.dairy.cachinghardware.CachingServo;


public class Hood extends Subsystem {
    private final CachingServo hood;

    public static final double UP_POSITION = 1;
    public static final double DOWN_POSITION = 0.27;

    public enum State {
        RADAR, // Use Radar to determine the hood angle
        DOWN, // Force the hood to stay at the down position
        FORCE_DOWN, // Force the hood down by setting the servo's position to 0, causing the gear to possibly skip
    }
    public State state = State.RADAR;

    private double percentPos = 0; // scaled, down pos = 0.0, up pos = 1.0

    public Hood(Robot r) {
        super(r);

        hood = new CachingServo(r.hardwareMap.get(Servo.class, "hood"));
    }


    @Override
    public void periodic() {
        switch (state) {
            case RADAR:
                if (r.radar.getIsValid()) {
                    percentPos = r.radar.getHoodPosition();
                }
                else {
                    percentPos = r.sotm.getHoodPosition();
                }
                double actualPos = Range.scale(percentPos, 0, 1, DOWN_POSITION, UP_POSITION);
                hood.setPosition(actualPos);
                break;
            case DOWN:
                hood.setPosition(DOWN_POSITION);
                break;
            case FORCE_DOWN:
                hood.setPosition(0);
                break;
        }

    }

    @SuppressLint("DefaultLocale")
    @Override
    public void debug() {
        r.telemetry.addData("Hood - Position", String.format("%1.2f", percentPos));
    }
}
