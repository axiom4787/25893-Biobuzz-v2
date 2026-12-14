package org.firstinspires.ftc.teamcode.opmodes.teleop;


import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;


@TeleOp
public class Teleop extends RobotOpMode {
    @Override
    public OpModeType opModeType() {
        return OpModeType.TELEOP;
    }

    @Override
    public void init() {
        super.init();

        gamepad1.setTriggerThreshold(0.3f);
    }

    @Override
    public void start() {
        super.start();

        robot.turret.state = Turret.State.ZERO;
        robot.shooter.state = Shooter.State.AUTO_VELOCITY;
        robot.limeLight.active = true;
    }

    @Override
    public void periodic() {
        super.periodic();

        double trigger = gamepad1.right_trigger;
        double slowdownMultiplier = (trigger > 0.05f) ? 0.5 : 1;


        // Field centric driving
        robot.drivetrain.drive(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * slowdownMultiplier,
                -gamepad1.left_stick_x * slowdownMultiplier,
                -gamepad1.right_stick_x * slowdownMultiplier,
                robot.drivetrain.pose().heading()
        ), false);


        // Collecting game elements from the ground: left trigger
        if (gamepad1.leftTriggerWasPressed()) {
            robot.collectGround()
                    .until(() -> !gamepad1.left_trigger_pressed)
                    .schedule();
        }

        // Collecting game elements from flowers: left bumper
        if (gamepad1.leftBumperWasPressed()) {
            robot.collectFlower()
                    .until(() -> !gamepad1.left_bumper)
                    .schedule();
        }

        // Reverse the intake in case of nectar
        if (gamepad1.rightBumperWasPressed()) {
            robot.uncollect()
                    .until(() -> !gamepad1.right_bumper)
                    .schedule();
        }

        // Shoot stored game elements: right trigger
        if (gamepad1.rightTriggerWasPressed()) { //  && Math.abs(robot.turret.getErrorDegrees()) < 10
            robot.shoot()
                    .until(() -> !gamepad1.right_trigger_pressed)
                    .schedule();
        }

        if (gamepad1.a) {
            robot.drivetrain.setPose(Drivetrain.RELOCALIZATION_PARK_CORNER);
        }

        if (gamepad1.x) {
            robot.drivetrain.setPose(new Pose(8, 8, 0));
        }

        if (gamepad1.y) {
            robot.turret.resetPosition();
        }

        if (gamepad1.bWasPressed()) {
            if (robot.turret.state == Turret.State.ZERO) {
                robot.turret.state = Turret.State.AUTO_AIM;
            } else {
                robot.turret.state = Turret.State.ZERO;
            }
        }

        if (gamepad2.bWasPressed()) {
            robot.turret.state = Turret.State.ZERO;
        } else if (gamepad2.bWasReleased()) {
            robot.turret.state = Turret.State.AUTO_AIM;
        }

        if (gamepad2.dpadLeftWasPressed()) {
            robot.turret.adjustZeroPosition(-1);
        } else if (gamepad2.dpadRightWasPressed()) {
            robot.turret.adjustZeroPosition(1);
        } else if (gamepad2.leftTriggerWasPressed()) {
            robot.turret.adjustZeroPosition(-4);
        } else if (gamepad2.rightTriggerWasPressed()) {
            robot.turret.adjustZeroPosition(4);
        }
    }
}
