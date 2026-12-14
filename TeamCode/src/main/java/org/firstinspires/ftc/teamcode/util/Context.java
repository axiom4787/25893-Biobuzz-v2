package org.firstinspires.ftc.teamcode.util;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import dev.frozenmilk.dairy.cachinghardware.CachingCRServo;
import dev.frozenmilk.dairy.cachinghardware.CachingDcMotor;
import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;
import dev.frozenmilk.dairy.cachinghardware.CachingServo;


public class Context {
    private final OpMode opMode;
    private final CachingVoltageSensor voltageSensor;

    public Context(OpMode opMode) {
        this.opMode = opMode;

        voltageSensor = new CachingVoltageSensor(opMode.hardwareMap);
    }

    public void log(String line) {
        opMode.telemetry.addLine(line);
    }

    public void log(String key, Object value) {
        opMode.telemetry.addData(key, value);
    }

    public void log(String key, String format, Object... args) {
        opMode.telemetry.addData(key, format, args);
    }


    /// Create a new DcMotor with specified name
    public CachingDcMotor motor(String name) {
        return new CachingDcMotor(opMode.hardwareMap.get(DcMotor.class, name));
    }

    /// Create a new DcMotorEx with specified name
    public CachingDcMotorEx motorEx(String name) {
        return new CachingDcMotorEx(opMode.hardwareMap.get(DcMotorEx.class, name));
    }

    /// Create a new Servo with specified name
    public CachingServo servo(String name) {
        return new CachingServo(opMode.hardwareMap.get(Servo.class, name));
    }

    /// Create a new CRServo with specified name
    public CachingCRServo crServo(String name) {
        return new CachingCRServo(opMode.hardwareMap.get(CRServo.class, name));
    }

    /// Get the caching voltage sensor
    public CachingVoltageSensor voltageSensor() {
        return voltageSensor;
    }

    public HardwareMap hardwareMap() {
        return opMode.hardwareMap;
    }
}
