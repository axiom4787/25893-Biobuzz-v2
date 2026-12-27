package org.firstinspires.ftc.teamcode.subsystems;


import android.annotation.SuppressLint;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.skeletonarmy.marrow.zones.Point;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.FieldConstants;
import org.firstinspires.ftc.teamcode.util.Subsystem;


public class Drivetrain extends Subsystem {
    public static final Pose RELOCALIZATION_PARK_CORNER = new Pose(8,141.5-8,0);

    private final Follower follower;
    private Pose poseToSet = null;
    private Path pathToSet = null;
    // Setting poses and paths must be done in onNewPinpointDataAvailable.
    private final GoBildaPinpointDriver pinpoint;

    public Drivetrain(Robot robot) {
        super(robot);

        follower = context.createFollower();
        pinpoint = context.pinpoint();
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

    @Override
    public void onNewPinpointData() {
        robot.pinpointLoopTimer.update();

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
    public void init() {
        pinpoint.resetPosAndIMU();
    }

    @Override
    @SuppressLint("DefaultLocale")
    public void periodic() {
        if (!robot.useBlaze) follower.update();

        robot.log("Drivetrain:");
        robot.log(
                "- Position",
                String.format(
                        "X=%3.2f, Y=%3.2f, H=%5.2f°",
                        pose().x(),
                        pose().y(),
                        Math.toDegrees(pose().heading())
                )
        );
        robot.log(
                "- Velocity",
                String.format(
                        "X=%2.2f, Y=%2.2f, H=%3.2f",
                        follower.velocity().vx,
                        follower.velocity().vy,
                        follower.velocity().omega
                )
        );
        robot.log("- Distance to goal", getDistanceToGoal());
        robot.log("- Follower state", follower.mode());
    }
}
