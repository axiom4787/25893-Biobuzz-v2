package org.firstinspires.ftc.teamcode;


import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerDescorer;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.subsystems.SOTM;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Constants;

import java.util.List;


public class Robot {
    public Alliance alliance = Alliance.RED;

    public final OpMode o;
    public final HardwareMap hardwareMap;
    public final Telemetry telemetry;
    public final Gamepad gamepad;

    private final List<LynxModule> allHubs;
    private final ElapsedTime loopTimer = new ElapsedTime();
    public double lastLoopTimeMs = 0;

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Transfer transfer;
    public final Blocker blocker;
    public final FlowerDescorer descorer;
    public final SOTM sotm;
    public final Shooter shooter;
    public final Turret turret;
    public final Hood hood;
//    public final Lights lights;
//    public final LimeLight limeLight;

    public Robot(OpMode o) {
        this.o = o;
//        telemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry = o.telemetry;
        hardwareMap = o.hardwareMap;
        gamepad = o.gamepad1;

        drivetrain = new Drivetrain(this);
        intake = new Intake(this);
        transfer = new Transfer(this);
        blocker = new Blocker(this);
        descorer = new FlowerDescorer(this);
        sotm = new SOTM(this);
        shooter = new Shooter(this);
        turret = new Turret(this);
        hood = new Hood(this);
//        lights = new Lights(this);
//        limeLight = new LimeLight(this);

        allHubs = o.hardwareMap.getAll(LynxModule.class);
        allHubs.forEach((m) -> m.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL));
    }

    public void start() {
        Scheduler.reset();

        Scheduler.schedule(infinite(() -> {
            drivetrain.periodic();
            intake.periodic();
            transfer.periodic();
            blocker.periodic();
            descorer.periodic();
            sotm.periodic();
            shooter.periodic();
            turret.periodic();
            hood.periodic();
//            lights.periodic();
//            limeLight.periodic();
        }));

        loopTimer.reset();
    }

    public void periodic() {
        allHubs.forEach(LynxModule::clearBulkCache);
        lastLoopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();

        Scheduler.execute();
    }

    public void debug() {
        drivetrain.debug();
        intake.debug();
        transfer.debug();
        blocker.debug();
        descorer.debug();
        shooter.debug();
        turret.debug();
        hood.debug();
        sotm.debug();
//        lights.debug();
//        limeLight.debug();

        telemetry.addData("Misc - Last loop time (ms)", lastLoopTimeMs);
        telemetry.update();
    }


    /// Run code to reset all subsystems for teleop after running an auto opmode
    public void resetForTeleop() {
        drivetrain.resetForTeleOp();
        intake.resetForTeleOp();
        transfer.resetForTeleOp();
        blocker.resetForTeleOp();
        descorer.resetForTeleOp();
        sotm.resetForTeleOp();
        shooter.resetForTeleOp();
        turret.resetForTeleOp();
        hood.resetForTeleOp();
//        lights.resetForTeleOp();
//        limeLight.resetForTeleOp();
    }


    /// Run code to reset all subsystems for autonomous
    public void resetForAutonomous() {
        drivetrain.resetForAutonomous();
        intake.resetForAutonomous();
        transfer.resetForAutonomous();
        blocker.resetForAutonomous();
        descorer.resetForAutonomous();
        sotm.resetForAutonomous();
        shooter.resetForAutonomous();
        turret.resetForAutonomous();
        hood.resetForAutonomous();
//        lights.resetForAutonomous();
//        limeLight.resetForAutonomous();
    }


    /// Shoot all possessed game elements.
    /// Runs for a configured amount of time.
    public Command shootAll() {
        return shootAll(0);
    }


    /// Shoot all possessed game elements.
    /// Runs for a configured amount of time + `additionalShootTime`.
    public Command shootAll(double additionalShootTime) {
        return sequential(
                blocker.unblock(),
                intake.in(),
                transfer.in(),
                waitMs(Constants.SHOOT_TIME + additionalShootTime),
                blocker.block(),
                intake.idle(),
                transfer.idle()
        ).requiring(shooter, transfer, blocker, shooter);
    }


    /// Shoot.
    /// Runs until interrupted.
    public Command shoot() {
        return new CommandBuilder()
                .setStart(() -> Scheduler.schedule(
                        blocker.unblock(),
                        intake.in(),
                        transfer.in()
                ))
                .setDone(() -> false)
                .setEnd((endCondition) -> Scheduler.schedule(
                        blocker.block(),
                        intake.idle(),
                        transfer.idle()
                ))
                .requiring(blocker, intake, transfer)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(10);
    }


    /// Outtake by reversing the intake and transfer in case of intaking nectar or overposession.
    /// Runs until interrupted.
    public Command uncollect() {
        return new CommandBuilder()
                .setStart(() -> Scheduler.schedule(
                        intake.out(),
                        transfer.out()
                ))
                .setEnd((endCondition) -> Scheduler.schedule(
                        intake.idle(),
                        transfer.idle()
                ))
                .requiring(intake, transfer)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(7);
    }


    /// Collect pollen from the ground by running the intake.
    /// Runs until interrupted.
    public Command collectGround() {
        return new CommandBuilder()
                .setStart(() -> Scheduler.schedule(
                        blocker.block(),
                        intake.in(),
                        transfer.in()
                ))
                .setEnd((endCondition) -> Scheduler.schedule(
                        intake.idle(),
                        transfer.idle()
                ))
                .requiring(intake, transfer, blocker)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(8);
    }


    /// Collect pollen from flowers by lowering the descorer and running the intake.
    public Command collectFlower() {
        return new CommandBuilder()
                .setStart(() -> Scheduler.schedule(
                        blocker.block(),
                        intake.in(),
                        transfer.in(),
                        descorer.deploy()
                ))
                .setEnd((endCondition) -> Scheduler.schedule(
                        intake.idle(),
                        transfer.idle(),
                        descorer.stow()
                ))
                .requiring(intake, transfer, blocker, descorer)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(9);
    }


    /// Lower the flower arm
    public Command lowerFlowerArm() {
        return new CommandBuilder()
                .setStart(() -> Scheduler.schedule(
                        descorer.deploy()
                ))
                .setEnd((endCondition -> Scheduler.schedule(
                        descorer.stow()
                )))
                .requiring(descorer)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(6);
    }


    /// Disable the robot
    public Command disable() {
        return instant(() -> Scheduler.schedule(
                intake.idle(),
                transfer.idle(),
                turret.setState(Turret.State.DISABLED),
                shooter.setState(Shooter.State.DISABLED),
                instant(() -> drivetrain.follower().stop())
        )).setPriority(25893).requiring(intake, transfer, blocker, descorer, turret, shooter, drivetrain);
    }


    /// Follow a path
    public Command follow(Path path) {
        return PedroCommands.follow(drivetrain.follower(), path);
    }
}
