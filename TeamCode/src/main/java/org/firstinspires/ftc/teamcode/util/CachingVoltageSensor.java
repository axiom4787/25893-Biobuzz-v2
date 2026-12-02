package org.firstinspires.ftc.teamcode.util;


import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;


public class CachingVoltageSensor {
    public static final double DEFAULT_VOLTAGE = 12.5;

    private final HardwareMap m;
    private VoltageSensor sensor;

    private final ElapsedTime timer = new ElapsedTime();
    private final RollingAverage rollingAverage = new RollingAverage(5);

    public CachingVoltageSensor(HardwareMap hardwareMap) {
        m = hardwareMap;
        timer.reset();

        attemptToFindValidVoltageSensor();
        double firstVoltage = DEFAULT_VOLTAGE;
        if (sensor != null) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) firstVoltage = voltage;
        }
        rollingAverage.addNumber(firstVoltage);
    }

    public double getVoltage() {
        if (timer.seconds() < 5) {
            return avg();
        }
        timer.reset();

        if (sensor == null) {
            attemptToFindValidVoltageSensor();
        }
        if (sensor == null) {
            // Maybe add DEFAULT_VOLTAGE to the rolling average?
            // I think it's better to preserve the last seen voltage
            // than to have the voltage approach DEFAULT_VOLTAGE
            return avg();
        }

        double voltage = sensor.getVoltage();
        if (voltage <= 0) {
            sensor = null;
            return avg();
        }

        rollingAverage.addNumber(voltage);

        return avg();
    }

    /// Attempt to find a voltage sensor that reports good values,
    /// uses the first found valid one.
    /// Sensor will be set to null if none is found
    private void attemptToFindValidVoltageSensor() {
        sensor = null;
        for (VoltageSensor s : m.voltageSensor) {
            if (s.getVoltage() > 0.0) {
                sensor = s;
                break;
            }
        }
    }

    private double avg() {
        return rollingAverage.getAverage();
    }
}
