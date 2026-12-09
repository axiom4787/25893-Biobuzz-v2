package org.firstinspires.ftc.teamcode.util;

import com.skeletonarmy.marrow.zones.CompositeZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

@SuppressWarnings("SuspiciousNameCombination")
public class FieldConstants {
    public static final double FIELD_WIDTH = 141.5;
    public static final double HALF_FIELD_WIDTH = FIELD_WIDTH / 2;

    private static final double HALF_HIVE_FRAME_SUPPORT_LENGTH = 40 / 2.0;
    private static final double HIVE_FRAME_SUPPORT_WIDTH = 3;
    private static final double HALF_HIVE_SPACE_BETWEEN_SUPPORTS = 48 / 2.0;

    public static final CompositeZone HIVE_SUPPORT_ZONE = new CompositeZone(
            new PolygonZone(
                    new Point(
                            HALF_FIELD_WIDTH - HALF_HIVE_SPACE_BETWEEN_SUPPORTS - HIVE_FRAME_SUPPORT_WIDTH,
                            HALF_FIELD_WIDTH - HALF_HIVE_FRAME_SUPPORT_LENGTH
                    ),
                    new Point(
                            HALF_FIELD_WIDTH - HALF_HIVE_SPACE_BETWEEN_SUPPORTS,
                            HALF_FIELD_WIDTH - HALF_HIVE_FRAME_SUPPORT_LENGTH
                    ),
                    new Point(
                            HALF_FIELD_WIDTH - HALF_HIVE_SPACE_BETWEEN_SUPPORTS,
                            HALF_FIELD_WIDTH + HALF_HIVE_FRAME_SUPPORT_LENGTH
                    ),
                    new Point(
                            HALF_FIELD_WIDTH - HALF_HIVE_SPACE_BETWEEN_SUPPORTS - HIVE_FRAME_SUPPORT_WIDTH,
                            HALF_FIELD_WIDTH + HALF_HIVE_FRAME_SUPPORT_LENGTH
                    )
            ),
            new PolygonZone(
                    new Point(
                            HALF_FIELD_WIDTH + HALF_HIVE_SPACE_BETWEEN_SUPPORTS + HIVE_FRAME_SUPPORT_WIDTH,
                            HALF_FIELD_WIDTH - HALF_HIVE_FRAME_SUPPORT_LENGTH
                    ),
                    new Point(
                            HALF_FIELD_WIDTH + HALF_HIVE_SPACE_BETWEEN_SUPPORTS,
                            HALF_FIELD_WIDTH - HALF_HIVE_FRAME_SUPPORT_LENGTH
                    ),
                    new Point(
                            HALF_FIELD_WIDTH + HALF_HIVE_SPACE_BETWEEN_SUPPORTS,
                            HALF_FIELD_WIDTH + HALF_HIVE_FRAME_SUPPORT_LENGTH
                    ),
                    new Point(
                            HALF_FIELD_WIDTH + HALF_HIVE_SPACE_BETWEEN_SUPPORTS + HIVE_FRAME_SUPPORT_WIDTH,
                            HALF_FIELD_WIDTH + HALF_HIVE_FRAME_SUPPORT_LENGTH
                    )
            )
    );
    private static Position left(Position p) {
        return new Position(p.unit, p.x, FIELD_WIDTH - p.y, p.z, 0);
    }
    public static final class GoalPoints {
        private final Position closeBackBottom;
        private final Position closeBackTop;
        private final Position midBackTop;
        private final Position farBackTop;
        private final Position farBackBottom;
        private final Position closeFrontBottom;
        private final Position farFrontBottom;
        public GoalPoints(boolean left, Position closeBackBottom, Position closeBackTop, Position midBackTop, Position farBackTop, Position farBackBottom, Position closeFrontBottom, Position farFrontBottom) {
            if (left) {
                this.closeBackBottom = left(closeBackBottom);
                this.closeBackTop = left(closeBackTop);
                this.midBackTop = left(midBackTop);
                this.farBackTop = left(farBackTop);
                this.farBackBottom = left(farBackBottom);
                this.closeFrontBottom = left(closeFrontBottom);
                this.farFrontBottom = left(farFrontBottom);
                return;
            }
            this.closeBackBottom = closeBackBottom;
            this.closeBackTop = closeBackTop;
            this.midBackTop = midBackTop;
            this.farBackTop = farBackTop;
            this.farBackBottom = farBackBottom;
            this.closeFrontBottom = closeFrontBottom;
            this.farFrontBottom = farFrontBottom;
        }
        public Position getCloseBackBottom() {
            return closeBackBottom;
        }
        public Position getCloseBackTop() {
            return closeBackTop;
        }
        public Position getMidBackTop() {
            return midBackTop;
        }
        public Position getFarBackTop() {
            return farBackTop;
        }
        public Position getFarBackBottom() {
            return farBackBottom;
        }
        public Position getCloseFrontBottom() {
            return closeFrontBottom;
        }
        public Position getFarFrontBottom() {
            return farFrontBottom;
        }
    }
    public static final GoalPoints RIGHT_GOAL_POINTS = new GoalPoints(false,
            new Position(DistanceUnit.INCH, 50.3,62.2398693,49.3824356, 0),
            new Position(DistanceUnit.INCH, 50.3,64.9614604,54.0963696, 0),
            new Position(DistanceUnit.INCH, 58.9,67.7091604,58.8555256, 0),
            new Position(DistanceUnit.INCH, 67.5,64.9614604,54.0963696, 0),
            new Position(DistanceUnit.INCH, 67.5,62.2398693,49.3824356, 0),
            new Position(DistanceUnit.INCH, 48.9,52.36,53.47, 0),
            new Position(DistanceUnit.INCH, 68.9,52.36,53.47,0));
    public static final GoalPoints LEFT_GOAL_POINTS = new GoalPoints(true,
            new Position(DistanceUnit.INCH, 50.3,62.2398693,49.3824356, 0),
            new Position(DistanceUnit.INCH, 50.3,64.9614604,54.0963696, 0),
            new Position(DistanceUnit.INCH, 58.9,67.7091604,58.8555256, 0),
            new Position(DistanceUnit.INCH, 67.5,64.9614604,54.0963696, 0),
            new Position(DistanceUnit.INCH, 67.5,62.2398693,49.3824356, 0),
            new Position(DistanceUnit.INCH, 48.9,52.36,53.47, 0),
            new Position(DistanceUnit.INCH, 68.9,52.36,53.47,0));
    // "goal lip" = center of the bottom lip of the goal, aim lower = less bounceouts
    public static final double RIGHT_GOAL_LIP_Y = 52.3622;
    public static final double LEFT_GOAL_LIP_Y = FIELD_WIDTH - RIGHT_GOAL_LIP_Y;
    public static final double GOAL_LIP_HEIGHT = 53.4645; // bot dogs reference
    public static final double GOAL_VERT_CLEARANCE = 2.4; // how much to clear lip by
    public static final double TARGET_HEIGHT = GOAL_LIP_HEIGHT + GOAL_VERT_CLEARANCE;
    public static final double GOAL_CENTER_X = 58.8976;
    public static final Position RIGHT_GOAL_TARGET = new Position(DistanceUnit.INCH,
            GOAL_CENTER_X, RIGHT_GOAL_LIP_Y, TARGET_HEIGHT, 0);
    public static final Position LEFT_GOAL_TARGET = new Position(DistanceUnit.INCH,
            GOAL_CENTER_X, LEFT_GOAL_LIP_Y, TARGET_HEIGHT, 0);

    // turret constraints
    public static final double MAX_SAFE_SHOOTER_TPS = 2200;
    public static final double FLYWHEEL_RADIUS = 1.89;
    public static final double TURRET_FORWARD_OFFSET = -0.762; // the cad does not lie
    public static final double BALL_LAUNCH_HEIGHT = 11.36; // top of turret-ish, inches
    public static final double MAX_HOOD_ANGLE = Math.toRadians(65); // radians
    public static final double MIN_HOOD_ANGLE = Math.toRadians(17.5); // radians, just for ref
    public static final double GOAL_ABOVE_TURRET = TARGET_HEIGHT - BALL_LAUNCH_HEIGHT;
    public static final double MIN_HORIZONTAL_FROM_GOAL = 30.5; // calculated with desmos I promise
//    public static final double RIGHT_SCORING_ZONE_BOUND
//            = RIGHT_GOAL_LIP_Y - MIN_HORIZONTAL_FROM_GOAL;
//    public static final double LEFT_SCORING_ZONE_BOUND = FIELD_WIDTH - RIGHT_SCORING_ZONE_BOUND;

    public static final PolygonZone RIGHT_SCORING_ZONE = new PolygonZone(
            new Point(0, 0),
            new Point(FIELD_WIDTH, 0),
            new Point(FIELD_WIDTH, RIGHT_GOAL_LIP_Y),
            new Point(0, RIGHT_GOAL_LIP_Y)
    );
    public static final PolygonZone LEFT_SCORING_ZONE = new PolygonZone(
            new Point(0, FIELD_WIDTH),
            new Point(FIELD_WIDTH, FIELD_WIDTH),
            new Point(FIELD_WIDTH, LEFT_GOAL_LIP_Y),
            new Point(0, LEFT_GOAL_LIP_Y)
    );
}
