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

import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerDescorer;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.LimeLight;
import org.firstinspires.ftc.teamcode.subsystems.Radar;
import org.firstinspires.ftc.teamcode.subsystems.SOTM;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.Subsystem;

import java.util.List;

import dev.anygeneric.blazeftc.BlazeDummyPlug;
import dev.anygeneric.blazeftc.DummyPlugOpMode;
import dev.anygeneric.blazeftc.Hub;
import dev.anygeneric.blazeftc_pedro.Pedro3SingleDataLocalizer;
import kotlin.Unit;


public class Robot {
    public Alliance alliance = Alliance.RED;
    public OpModeType opModeType;
    public final Context context;

    public final OpMode o;
    public final HardwareMap hardwareMap;
//    public final Telemetry telemetry;
    public final TelemetryManager telemetry;
    public final Gamepad gamepad;

    private final List<LynxModule> allHubs;
    private final ElapsedTime loopTimer = new ElapsedTime();
    public final ElapsedTime pinpointLoopTimer = new ElapsedTime();
    public double lastLoopTimeMs = 0;
    public double lastPinpointLoopTimeMs = 0;

    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Transfer transfer;
    public final Blocker blocker;
    public final FlowerDescorer descorer;
    public final SOTM sotm;
    public final Radar radar;
    public final Shooter shooter;
    public final Turret turret;
    public final Hood hood;
    public final Lights lights;
    public final LimeLight limeLight;

    public final List<Subsystem> subsystems;

    public Robot(OpMode o) {
        context = new Context(o);

        this.o = o;
        telemetry = PanelsTelemetry.INSTANCE.getTelemetry(); // Panels
//        telemetry = o.telemetry; // Non panels
        hardwareMap = o.hardwareMap;
        gamepad = o.gamepad1;

        drivetrain = new Drivetrain(this);
        intake = new Intake(this);
        transfer = new Transfer(this);
        blocker = new Blocker(this);
        descorer = new FlowerDescorer(this);
        sotm = new SOTM(this);
        radar = new Radar(this);
        shooter = new Shooter(this);
        turret = new Turret(this);
        hood = new Hood(this);
        lights = new Lights(this);
        limeLight = new LimeLight(this);

        subsystems = List.of(drivetrain, intake, transfer, blocker, descorer, radar, sotm, shooter, turret, hood, lights, limeLight);

        allHubs = o.hardwareMap.getAll(LynxModule.class);
        allHubs.forEach((m) -> m.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL));
    }

    public void init() {
        Scheduler.reset();

        subsystems.forEach(s -> s.init(opModeType));
    }

    public void initPeriodic() {
        subsystems.forEach(s -> s.initPeriodic(opModeType));

        Scheduler.execute();

        telemetry.update();
    }

    public void applyAccelerations() {
        Pedro3SingleDataLocalizer.setup(drivetrain.follower(), drivetrain::onNewPinpointDataAvailable);

        BlazeDummyPlug.engageBulkReadAcceleration(hardwareMap, Hub.CtrlHub, 1, () -> Unit.INSTANCE);
    }

    public void start() {
        Scheduler.reset();

        subsystems.forEach(s -> s.start(opModeType));

        loopTimer.reset();
        pinpointLoopTimer.reset();
    }

    public void periodic() {
        allHubs.forEach(LynxModule::clearBulkCache);
        lastLoopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();

        subsystems.forEach(s -> s.periodic(opModeType));

        Scheduler.execute();

        telemetry.addData("Misc - Last loop time (ms)", lastLoopTimeMs);
        telemetry.addData("Misc - Last pinpoint loop time (ms)", lastPinpointLoopTimeMs);
//         telemetry.update(); // Non panels
        telemetry.update(o.telemetry); // Panels
        telemetry.update();
    }

    public void stop() {
        subsystems.forEach(s -> s.stop(opModeType));

        Scheduler.reset();
    }



    /// Shoot all possessed game elements.
    /// Runs for a configured amount of time.
    public Command shootAll() {
        return shootAll(0);
    }

    public Command shootAllSlow() {
        return shootAllSlow(0);
    }

    public Command shootAllSlow(double additionalShootTime) {
        return sequential(
                blocker.unblock(),
                intake.slow(),
                transfer.slow(),
                waitMs(RobotConstants.SHOOT_TIME + additionalShootTime),
                blocker.block(),
                intake.idle(),
                transfer.idle()
        ).requiring(shooter, transfer, blocker, shooter);
    }



    /// Shoot all possessed game elements.
    /// Runs for a configured amount of time + `additionalShootTime`.
    public Command shootAll(double additionalShootTime) {
        return sequential(
                blocker.unblock(),
                intake.in(),
                transfer.in(),
                waitMs(RobotConstants.SHOOT_TIME + additionalShootTime),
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
