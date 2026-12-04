package org.firstinspires.ftc.teamcode.subsystems;


import android.annotation.SuppressLint;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.skeletonarmy.marrow.zones.Point;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Constants;
import org.firstinspires.ftc.teamcode.util.Subsystem;


public class Drivetrain extends Subsystem {
    public static final Pose RELOCALIZATION_PARK_CORNER = new Pose(8,141.5-8,0);
    public static Pose poseStorage = RELOCALIZATION_PARK_CORNER;

    private final Follower follower;

    public Drivetrain(Robot r) {
        super(r);

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(r.hardwareMap);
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
        follower.setPose(pose);
    }

    public Position getGoalPos() {
        return pose().y() > Constants.HALF_FIELD_WIDTH ? Constants.LEFT_GOAL_TARGET : Constants.RIGHT_GOAL_TARGET;
    }

    public Position getTurretPos() {
        Pose robotPose = pose();
        double heading = robotPose.heading();
        return new Position(DistanceUnit.INCH,
                robotPose.x() + Constants.TURRET_FORWARD_OFFSET * Math.cos(heading),
                robotPose.y() + Constants.TURRET_FORWARD_OFFSET * Math.sin(heading),
                Constants.BALL_LAUNCH_HEIGHT,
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
        boolean inZone = Constants.LEFT_SCORING_ZONE.contains(turret)
                || Constants.RIGHT_SCORING_ZONE.contains(turret);
        boolean awayFromGoal = getDistanceToGoal() > Constants.MIN_HORIZONTAL_FROM_GOAL;
        return inZone && awayFromGoal;
    }

    public Follower follower() {
        return follower;
    }

    @Override
    public void resetForTeleOp() {
        setPose(poseStorage);
    }

    @Override
    public void periodic() {
        follower.update();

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
