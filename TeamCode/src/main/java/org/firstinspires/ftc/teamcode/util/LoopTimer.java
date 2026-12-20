package org.firstinspires.ftc.teamcode.util;


import com.qualcomm.robotcore.util.ElapsedTime;


public class LoopTimer extends ElapsedTime {
    private double lastLoopTimeMs = 0;

    public double getLastLoopTimeMs() {
        return lastLoopTimeMs;
    }

    public void update() {
        lastLoopTimeMs = super.milliseconds();
        super.reset();
    }
}
