package org.firstinspires.ftc.teamcode.subsystems;


import android.annotation.SuppressLint;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.skeletonarmy.marrow.zones.Point;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.util.FieldConstants;
import org.firstinspires.ftc.teamcode.util.Subsystem;


public class Drivetrain extends Subsystem {
    public static final Pose RELOCALIZATION_PARK_CORNER = new Pose(8,141.5-8,0);
    public static Pose poseStorage = RELOCALIZATION_PARK_CORNER;

    private final Follower follower;
    private Pose poseToSet = null;
    private Path pathToSet = null;
    // Setting poses and paths must be done in onNewPinpointDataAvailable.

    public Drivetrain(Robot r) {
        super(r);

        follower = PedroConstants.create(r.hardwareMap);
    }

    public void drive(DrivePowers powers, boolean hold) {
        if (hold) {
            ManualDrive.driveOrHold(follower, powers, 0.0, 0.2);
        } else {
            follower.manual(powers);
        }
    }

    public Pose pose() {
        return follower.pose();
    }

    public Velocity velocity() {
        return follower.velocity();
    }

    public void setPose(Pose pose) {
        poseToSet = pose;
    }

    public void follow(Path path) {
        pathToSet = path;
    }

    public Position getGoalPos() {
        return pose().y() > FieldConstants.HALF_FIELD_WIDTH ? FieldConstants.LEFT_GOAL_TARGET : FieldConstants.RIGHT_GOAL_TARGET;
    }

    public Position getTurretPos() {
        Pose robotPose = pose();
        double heading = robotPose.heading();
        return new Position(DistanceUnit.INCH,
                robotPose.x() + FieldConstants.TURRET_FORWARD_OFFSET * Math.cos(heading),
                robotPose.y() + FieldConstants.TURRET_FORWARD_OFFSET * Math.sin(heading),
                FieldConstants.BALL_LAUNCH_HEIGHT,
                0);
    }

    public double getDistanceToGoal() {
        Position turretPos = getTurretPos();
        Position goalPose = getGoalPos();

        double dx = turretPos.x - goalPose.x;
        double dy = turretPos.y - goalPose.y;

        return Math.hypot(dx, dy);
    }

    public boolean isInScoringZone() {
        Position turretPos = getTurretPos();
        Point turret = new Point(turretPos.x, turretPos.y);
        boolean inZone = FieldConstants.LEFT_SCORING_ZONE.contains(turret)
                || FieldConstants.RIGHT_SCORING_ZONE.contains(turret);
        boolean awayFromGoal = getDistanceToGoal() > FieldConstants.MIN_HORIZONTAL_FROM_GOAL;
        return inZone && awayFromGoal;
    }

    public Follower follower() {
        return follower;
    }

    public void onNewPinpointDataAvailable() {
        r.lastPinpointLoopTimeMs = r.pinpointLoopTimer.milliseconds();
        r.pinpointLoopTimer.reset();

        if (poseToSet != null) {
            follower.setPose(poseToSet);
            poseToSet = null;
        }
        if (pathToSet != null) {
            follower.follow(pathToSet);
            pathToSet = null;
        }

        follower.update();
    }

    @Override
    public void resetForTeleOp() {
        setPose(poseStorage);
    }

    @Override
    public void periodic() {
        if (pose() != Pose.zero()) {
            poseStorage = pose();
        }
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void debug() {
        r.telemetry.addLine("Drivetrain:");
        r.telemetry.addData(
                "- Position",
                String.format(
                    "X=%3.2f, Y=%3.2f, H=%5.2f°",
                    pose().x(),
                    pose().y(),
                    Math.toDegrees(pose().heading())
                )
        );
        r.telemetry.addData(
                "- Velocity",
                String.format(
                    "X=%2.2f, Y=%2.2f, H=%3.2f",
                    follower.velocity().vx,
                    follower.velocity().vy,
                    follower.velocity().omega
                )
        );
        r.telemetry.addData("- Distance to goal", r.drivetrain.getDistanceToGoal());
        r.telemetry.addData("- Follower state", follower.mode());

        // Todo: draw the robot on the Panels field
//        FieldManager field = PanelsField.INSTANCE.getField();
//        field.
    }
}
