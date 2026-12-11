package org.firstinspires.ftc.teamcode.opmodes.util;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import dev.frozenmilk.dairy.cachinghardware.CachingDcMotorEx;

@TeleOp(name = "Tune & SysId Turret", group = "Util")
public class TuneTurret extends LinearOpMode {

    private static final double ENCODER_TICKS_PER_TURRET_ROTATION;

    static {
        double TICKS_PER_REV_ABSOLUTE_ENCODER_ROTATION = -8192;
        double GEAR_RATIO = 26.0 / 60.0; // Input gear teeth / output gear teeth
        ENCODER_TICKS_PER_TURRET_ROTATION = TICKS_PER_REV_ABSOLUTE_ENCODER_ROTATION / GEAR_RATIO;
    }

    private enum AutoStage {
        READY_TO_START,
        FULL_POWER_FORWARD,
        SETTLE_1,
        FULL_POWER_REVERSE,
        SETTLE_2,
        COMPLETE_SUCCESS,
        MANUAL_OVERRIDE
    }

    private AutoStage stage = AutoStage.READY_TO_START;
    private final ElapsedTime stageTimer = new ElapsedTime();

    private double fwdVelDegPerSec = 0.0;
    private double revVelDegPerSec = 0.0;
    private double fwdAccelDegPerSec2 = 0.0;
    private double revAccelDegPerSec2 = 0.0;

    private double maxPhysicalVelDegPerSec = 0.0;
    private double maxPhysicalAccelDegPerSec2 = 0.0;

    private double recommendedMaxVelDegPerSec = 0.0;
    private double recommendedMaxAccelDegPerSec2 = 0.0;

    private double filteredAccelRadPerSec2 = 0.0;
    private double lastVelRadPerSec = 0.0;

    private double manualPower = 0.0;

    private CachingDcMotorEx turret;

    public void zero() {
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        turret = new CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, "turret"));
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        zero();

        telemetry.addLine("Ready for Pure Open-Loop SysId Characterization.");
        telemetry.addLine("Press (A) on Gamepad 1 to START Open-Loop Characterization.");
        telemetry.update();

        waitForStart();

        long lastTime = System.nanoTime();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dtSec = (now - lastTime) / 1e9;
            lastTime = now;

            double currentAngleRad = getActualAngleRadians();
            double currentVelRadPerSec = getActualVelocityRadPerSec();

            // Measure acceleration from hardware velocity
            if (dtSec > 0.0001 && dtSec < 0.2) {
                double rawAccel = (currentVelRadPerSec - lastVelRadPerSec) / dtSec;
                double alphaAccel = 0.3;
                filteredAccelRadPerSec2 = alphaAccel * rawAccel + (1.0 - alphaAccel) * filteredAccelRadPerSec2;

                lastVelRadPerSec = currentVelRadPerSec;

                double currentVelDeg = Math.abs(Math.toDegrees(currentVelRadPerSec));
                double currentAccelDeg = Math.abs(Math.toDegrees(filteredAccelRadPerSec2));

                // Record peak physical metrics (ignoring first 100ms startup lag)
                if (stageTimer.seconds() > 0.1) {
                    if (stage == AutoStage.FULL_POWER_FORWARD) {
                        if (currentVelDeg > fwdVelDegPerSec) fwdVelDegPerSec = currentVelDeg;
                        if (currentAccelDeg > fwdAccelDegPerSec2) fwdAccelDegPerSec2 = currentAccelDeg;
                    } else if (stage == AutoStage.FULL_POWER_REVERSE) {
                        if (currentVelDeg > revVelDegPerSec) revVelDegPerSec = currentVelDeg;
                        if (currentAccelDeg > revAccelDegPerSec2) revAccelDegPerSec2 = currentAccelDeg;
                    }
                }
            }

            // --- Controls ---
            if (gamepad1.a) { // Start / Restart Auto Characterization
                resetAutoTuneData();
                setStage(AutoStage.FULL_POWER_FORWARD);
            } else if (gamepad1.b) { // Manual +1.0 power
                stage = AutoStage.MANUAL_OVERRIDE;
                manualPower = 1.0;
            } else if (gamepad1.x) { // Stop / Abort
                stage = AutoStage.MANUAL_OVERRIDE;
                manualPower = 0.0;
            } else if (gamepad1.y) { // Manual -1.0 power
                stage = AutoStage.MANUAL_OVERRIDE;
                manualPower = -1.0;
            }

            // --- Open-Loop State Machine ---
            double appliedPower = 0.0;

            switch (stage) {
                case READY_TO_START:
                    appliedPower = 0.0;
                    break;

                case FULL_POWER_FORWARD:
                    appliedPower = 1.0;
                    if (stageTimer.seconds() >= 1.5) {
                        setStage(AutoStage.SETTLE_1);
                    }
                    break;

                case SETTLE_1:
                    appliedPower = 0.0;
                    if (stageTimer.seconds() >= 1.0) {
                        setStage(AutoStage.FULL_POWER_REVERSE);
                    }
                    break;

                case FULL_POWER_REVERSE:
                    appliedPower = -1.0;
                    if (stageTimer.seconds() >= 1.5) {
                        setStage(AutoStage.SETTLE_2);
                    }
                    break;

                case SETTLE_2:
                    appliedPower = 0.0;
                    if (stageTimer.seconds() >= 0.5) {
                        maxPhysicalVelDegPerSec = Math.max(fwdVelDegPerSec, revVelDegPerSec);
                        maxPhysicalAccelDegPerSec2 = Math.max(fwdAccelDegPerSec2, revAccelDegPerSec2);

                        // Recommended settings with safety factor (85% velocity, 80% accel)
                        recommendedMaxVelDegPerSec = maxPhysicalVelDegPerSec * 0.85;
                        recommendedMaxAccelDegPerSec2 = maxPhysicalAccelDegPerSec2 * 0.80;

                        setStage(AutoStage.COMPLETE_SUCCESS);
                    }
                    break;

                case COMPLETE_SUCCESS:
                    appliedPower = 0.0;
                    break;

                case MANUAL_OVERRIDE:
                    appliedPower = manualPower;
                    break;
            }

            turret.setPower(appliedPower);

            // --- Telemetry Display ---
            telemetry.addData("=== STAGE ===", stage);
            telemetry.addData("Stage Timer", "%.1f s", stageTimer.seconds());
            telemetry.addData("Applied Motor Power", "%.2f", appliedPower);
            telemetry.addLine();

            telemetry.addData("Forward Max Velocity", "%.1f deg/s", fwdVelDegPerSec);
            telemetry.addData("Reverse Max Velocity", "%.1f deg/s", revVelDegPerSec);
            telemetry.addData("Forward Max Accel", "%.1f deg/s²", fwdAccelDegPerSec2);
            telemetry.addData("Reverse Max Accel", "%.1f deg/s²", revAccelDegPerSec2);
            telemetry.addLine();

            if (stage == AutoStage.COMPLETE_SUCCESS || stage == AutoStage.MANUAL_OVERRIDE) {
                telemetry.addLine("=========================================");
                telemetry.addLine("=== RECOMMENDED VALUES FOR Turret.java ===");
                telemetry.addLine("=========================================");
                telemetry.addData("MAX_VELOCITY_DEG_PER_SEC", "%.1f  (Physical Peak: %.1f deg/s)", recommendedMaxVelDegPerSec, maxPhysicalVelDegPerSec);
                telemetry.addData("MAX_ACCEL_DEG_PER_SEC2", "%.1f  (Physical Peak: %.1f deg/s²)", recommendedMaxAccelDegPerSec2, maxPhysicalAccelDegPerSec2);
                telemetry.addLine("=========================================");
                telemetry.addLine();
            }

            telemetry.addData("Actual Angle", "%.1f° (%.2f revs)", Math.toDegrees(currentAngleRad), currentAngleRad / (2.0 * Math.PI));
            telemetry.addData("Hardware Velocity", "%.1f deg/s (%.0f tps)", getActualVelocityDegPerSec(), turret.getVelocity());

            telemetry.addLine();
            telemetry.addLine("=== CONTROLS ===");
            telemetry.addLine("Press (A) to Run Open-Loop Characterization");
            telemetry.addLine("Press (B) for +1.0 Power | (Y) for -1.0 Power | (X) for 0 Power");

            telemetry.update();
        }
    }

    private void setStage(AutoStage newStage) {
        this.stage = newStage;
        this.stageTimer.reset();
    }

    private void resetAutoTuneData() {
        fwdVelDegPerSec = 0.0;
        revVelDegPerSec = 0.0;
        fwdAccelDegPerSec2 = 0.0;
        revAccelDegPerSec2 = 0.0;
        maxPhysicalVelDegPerSec = 0.0;
        maxPhysicalAccelDegPerSec2 = 0.0;
        recommendedMaxVelDegPerSec = 0.0;
        recommendedMaxAccelDegPerSec2 = 0.0;
    }

    public double getActualAngleRadians() {
        double currentTicks = turret.getCurrentPosition();
        double rotations = currentTicks / ENCODER_TICKS_PER_TURRET_ROTATION;
        return rotations * Math.PI * 2;
    }

    public double getActualVelocityRadPerSec() {
        double ticksPerSec = turret.getVelocity();
        double rotationsPerSec = ticksPerSec / ENCODER_TICKS_PER_TURRET_ROTATION;
        return rotationsPerSec * Math.PI * 2;
    }

    public double getActualVelocityDegPerSec() {
        return Math.toDegrees(getActualVelocityRadPerSec());
    }
}
