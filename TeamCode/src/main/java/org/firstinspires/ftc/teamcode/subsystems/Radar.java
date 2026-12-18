package org.firstinspires.ftc.teamcode.subsystems;


import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.FieldConstants;
import org.firstinspires.ftc.teamcode.util.OpModeType;
import org.firstinspires.ftc.teamcode.util.Subsystem;


public class Radar extends Subsystem {
    private double flywheelTPS; // ticks per second
    private double hoodPosition;
    private double turretAngleRad;
    private boolean isValid;
    public static final double G = 386.09; // gravity, inches/sec/sec
    public Radar(Robot robot) {
        super(robot);
    }

    public static class ShotSolution {
        private final double launchVel; // ticks per second
        private final double pitchAngle;
        private final double yawAngle;
        public boolean isValid;
        public ShotSolution(double launchVel, double pitchAngle, double yawAngle, boolean isValid) {
            this.launchVel = launchVel;
            this.pitchAngle = pitchAngle;
            this.yawAngle = yawAngle;
            this.isValid = isValid;
        }
        public double getLaunchVel() {
            return launchVel;
        }
        public double getPitchAngle() {
            return pitchAngle;
        }
        public double getYawAngle() {
            return yawAngle;
        }
        public double getFlywheelTPS() {
            return SOTM.TPSFromLaunchVel(launchVel);
        }
        public double getHoodPosition() {
            return SOTM.HoodPosFromAngle(pitchAngle);
        }
        public double getTurretAngle(double heading) {
            return Angle.normalizeSigned(yawAngle - (heading + Math.PI));
        }
    }
    private ShotSolution shotToPoint(Position launchPos, Position targetPos, double lipY, Position cylStart, double slopeM) {
        final double Z1 = FieldConstants.GOAL_LIP_HEIGHT; // i dont want to type allat
        final double C = FieldConstants.GOAL_VERT_CLEARANCE;
        double dx = targetPos.x - launchPos.x;
        double dy = targetPos.y - launchPos.y;
        double dz = targetPos.z - launchPos.z;
        double dr = Math.hypot(dx, dy);
        double yaw = Math.atan2(dy, dx);

        if (Math.abs(dy) < 1e-9) {
            double pitch = Math.atan2(dz, dr);
            return new ShotSolution(Double.POSITIVE_INFINITY, pitch, yaw, false);
        }

        double a = Math.atan2(Math.abs(dy), -Math.signum(dy) * dz);

        // Newton method to constrain shot parabola above clearance cylinder
        for (int i = 0; i < 6; i++) {
            double sinA = Math.sin(a);
            double cosA = Math.cos(a);

            double s = (lipY + C * cosA - launchPos.y) / dy;
            double ds = (-C *  sinA) / dy;

            double numH = Z1 + C * sinA - (launchPos.z + s * dz);
            double denH = s * (1.0 - s);
            double h = numH / denH;

            double dNumH = C * cosA - ds * dz;
            double dDenH = ds * (1.0 - 2.0 * s);
            double dh = (dNumH * denH - numH * dDenH) / (denH * denH); // lo dee hi mine hi dee lo o lo lo

            double g = dy * cosA + (dz + h * (1.0 - 2.0 * s)) * sinA;
            double dg = -dy * sinA
                    + (dh * (1.0 - 2.0 * s) - 2.0 * h * ds) * sinA
                    + (dz + h * (1.0 - 2.0 * s)) * cosA;

            if (Math.abs(dg) < 1e-12) {
                break;
            }

            a = Math.max(0.0, Math.min(Math.PI, a - g / dg));
        }

        double sinA = Math.sin(a);
        double cosA = Math.cos(a);
        double s = (lipY + C * cosA - launchPos.y) / dy;
        double h = Math.max(0.0, (Z1 + C * sinA - (launchPos.z + s * dz)) / (s * (1.0 - s)));

        double pitch = Math.atan2(dz + h, dr);
        double velocity = (h > 1e-9)
                ? Math.sqrt(G * (dr * dr + (dz + h) * (dz + h)) / (2.0 * h))
                : Double.POSITIVE_INFINITY;

        boolean valid = Double.isFinite(velocity)
                && pitch < FieldConstants.MAX_HOOD_ANGLE
                && passesInFrontOfCylinder(launchPos, targetPos, h, cylStart, slopeM, C);

        return new ShotSolution(velocity, pitch, yaw, valid);
    }

    /**
     * Checks that the trajectory J(t) = p0 + t*(p - p0) + (0, 0, h*t*(1 - t)) for t in [0, 1]
     * stays outside the infinite cylinder (radius {@code clearance}) parallel to the yz-plane
     * through {@code p2} with slope {@code slopeM} (dz/dy), and does not pass beneath it.
     */
    private static boolean passesInFrontOfCylinder(
            Position p0,
            Position p,
            double h,
            Position p2,
            double slopeM,
            double clearance
    ) {
        double norm = Math.hypot(1.0, slopeM);
        double uy = 1.0 / norm;
        double uz = slopeM / norm;

        double rx0 = p0.x - p2.x;
        double ry0 = p0.y - p2.y;
        double rz0 = p0.z - p2.z;

        double dx = p.x - p0.x;
        double dy = p.y - p0.y;
        double dz = p.z - p0.z;

        // 1) Check "does not go under the cylinder" when crossing x = p2.x
        if (Math.abs(dx) > 1e-9) {
            double tCross = (p2.x - p0.x) / dx;
            if (tCross >= 0.0 && tCross <= 1.0) {
                double yCross = p0.y + dy * tCross;
                double zCross = p0.z + (dz + h) * tCross - h * tCross * tCross;
                double zCyl = p2.z + slopeM * (yCross - p2.y);
                if (zCross < zCyl) {
                    return false;
                }
            }
        }

        // 2) Check "does not go inside the cylinder" (distance to infinite line >= clearance)
        double v1x = dx;
        double v1y = dy;
        double v1z = dz + h;
        double v2z = -h;

        // a0 = r0 x u, a1 = v1 x u, a2 = (0, 0, -h) x u (with ux = 0)
        double a0x = ry0 * uz - rz0 * uy;
        double a0y = -rx0 * uz;
        double a0z = rx0 * uy;

        double a1x = v1y * uz - v1z * uy;
        double a1y = -v1x * uz;
        double a1z = v1x * uy;

        double a2x = -v2z * uy;

        double c0 = a0x * a0x + a0y * a0y + a0z * a0z;
        double c1 = 2.0 * (a0x * a1x + a0y * a1y + a0z * a1z);
        double c2 = (a1x * a1x + a1y * a1y + a1z * a1z) + 2.0 * (a0x * a2x);
        double c3 = 2.0 * (a1x * a2x);
        double c4 = a2x * a2x;

        double clearanceSq = clearance * clearance;
        if (c0 < clearanceSq || (c0 + c1 + c2 + c3 + c4) < clearanceSq) {
            return false;
        }

        double[] roots = new double[3];
        int rootCount = solveCubicRoots(4.0 * c4, 3.0 * c3, 2.0 * c2, c1, roots);
        for (int i = 0; i < rootCount; i++) {
            double t = roots[i];
            if (t > 0.0 && t < 1.0) {
                double distSq = (((c4 * t + c3) * t + c2) * t + c1) * t + c0;
                if (distSq < clearanceSq) {
                    return false;
                }
            }
        }

        return true;
    }

    private static int solveCubicRoots(double a, double b, double c, double d, double[] outRoots) {
        double scale = Math.abs(b) + Math.abs(c) + Math.abs(d);
        int count = 0;

        if (Math.abs(a) <= 1e-8 * scale) {
            if (Math.abs(b) > 1e-12 * (Math.abs(c) + Math.abs(d))) {
                double disc = c * c - 4.0 * b * d;
                if (disc >= 0.0) {
                    double sq = Math.sqrt(disc);
                    outRoots[count++] = (-c - sq) / (2.0 * b);
                    outRoots[count++] = (-c + sq) / (2.0 * b);
                }
            } else if (Math.abs(c) > 1e-12) {
                outRoots[count++] = -d / c;
            }
            return count;
        }

        double bn = b / a;
        double cn = c / a;
        double dn = d / a;
        double shift = bn / 3.0;
        double pDep = cn - bn * shift;
        double qDep = dn - (bn * cn) / 3.0 + (2.0 * bn * bn * bn) / 27.0;
        double disc = (0.5 * qDep) * (0.5 * qDep) + (pDep / 3.0) * (pDep / 3.0) * (pDep / 3.0);

        if (disc > 0.0) {
            double sq = Math.sqrt(disc);
            outRoots[count++] = Math.cbrt(-0.5 * qDep + sq) + Math.cbrt(-0.5 * qDep - sq) - shift;
        } else if (disc == 0.0) {
            double uC = Math.cbrt(-0.5 * qDep);
            outRoots[count++] = 2.0 * uC - shift;
            outRoots[count++] = -uC - shift;
        } else {
            double rDep = Math.sqrt(-pDep / 3.0);
            double cosArg = Math.max(-1.0, Math.min(1.0, (-0.5 * qDep) / (rDep * rDep * rDep)));
            double phi = Math.acos(cosArg);
            for (int k = 0; k < 3; k++) {
                outRoots[count++] = 2.0 * rDep * Math.cos((phi + 2.0 * Math.PI * k) / 3.0) - shift;
            }
        }
        return count;
    }
    @Override
    public void periodic(OpModeType opModeType) {
        Position turretPos = robot.drivetrain.getTurretPos();
        boolean isLeft = turretPos.y > FieldConstants.HALF_FIELD_WIDTH;

        FieldConstants.GoalPoints points = isLeft ? FieldConstants.LEFT_GOAL_POINTS : FieldConstants.RIGHT_GOAL_POINTS;

        double lipY = isLeft ? FieldConstants.LEFT_GOAL_LIP_Y : FieldConstants.RIGHT_GOAL_LIP_Y;

        double slopeM = isLeft ? -Math.tan(Math.toRadians(60)) : Math.tan(Math.toRadians(60));

        ShotSolution s;

        if (turretPos.x > FieldConstants.GOAL_CENTER_X) {
            ShotSolution closeBackBottom = shotToPoint(turretPos, points.getCloseBackBottom(), lipY, points.getFarFrontBottom(), slopeM);
            if (closeBackBottom.isValid) {
                s = closeBackBottom;
            } else {
                s = shotToPoint(turretPos, points.getCloseBackTop(), lipY, points.getFarFrontBottom(), slopeM);
            }
        } else {
            ShotSolution farBackBottom = shotToPoint(turretPos, points.getFarBackBottom(), lipY, points.getCloseFrontBottom(), slopeM);
            if (farBackBottom.isValid) {
                s = farBackBottom;
            } else {
                s = shotToPoint(turretPos, points.getFarBackTop(), lipY, points.getCloseFrontBottom(), slopeM);
            }
        }
        flywheelTPS = s.getFlywheelTPS();
        hoodPosition = s.getHoodPosition();
        turretAngleRad = s.getTurretAngle(robot.drivetrain.pose().heading());
        isValid = s.isValid;

        context.log("Radar - Shot Valid", isValid);
    }

    public double getFlywheelTPS() {
        return flywheelTPS;
    }
    public double getHoodPosition() {
        return hoodPosition;
    }
    public double getTurretAngleRad() {
        return turretAngleRad;
    }
    public boolean getIsValid() {
        return isValid;
    }
}
