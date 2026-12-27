package org.firstinspires.ftc.teamcode.util;


import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;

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

    public GoBildaPinpointDriver pinpoint() {
        return opMode.hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
    }

    public Follower createFollower() {
        return PedroConstants.create(opMode.hardwareMap);
    }

    public GoBildaPrismDriver prismDriver() {
        return opMode.hardwareMap.get(GoBildaPrismDriver.class, "lights");
    }

    public Limelight3A limelight() {
        return opMode.hardwareMap.get(Limelight3A.class, "limelight");
    }
}
