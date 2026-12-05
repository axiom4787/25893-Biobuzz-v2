package org.firstinspires.ftc.teamcode.opmodes.teleop;


import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import dev.anygeneric.blazeftc.DummyPlugOpMode;


@TeleOp
public class Teleop extends DummyPlugOpMode {
    @Override
    public void runOpModeInBlaze() {
        initializeBlazeFTC();
        engageMotorAcceleration();

        Robot robot = new Robot(this);
        gamepad1.setTriggerThreshold(0.3f);

        waitForStart();

        robot.start();

        robot.resetForTeleop();
        robot.turret.state = Turret.State.DISABLED;
        robot.shooter.state = Shooter.State.AUTO_VELOCITY_REGRESSION;
        robot.limeLight.active = false;
        robot.lights.state = Lights.State.OFF;
        robot.applyAccelerations();

        runBlazeFTC(0);

        while (opModeIsActive()) {
            // Update subsystems and log to driver station
            robot.periodic();
            robot.debug();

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

            if (gamepad1.y) {
                robot.turret.resetPosition();
            }

            if (gamepad1.bWasPressed()) {
                if (robot.turret.state == Turret.State.DISABLED) {
                    robot.turret.state = Turret.State.AUTO_AIM_WITH_SOTM;
                } else {
                    robot.turret.state = Turret.State.DISABLED;
                }
            }
        }
    }
}
