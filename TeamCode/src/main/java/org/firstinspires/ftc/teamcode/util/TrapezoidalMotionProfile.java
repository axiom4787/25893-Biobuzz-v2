package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.util.Range;

/**
 * A real-time trapezoidal motion profile generator for 1D setpoint tracking.
 * Calculates profiled position and velocity given target position, maximum velocity,
 * maximum acceleration, and loop time dt.
 */
public class TrapezoidalMotionProfile {
    private double maxVelocity;
    private double maxAcceleration;

    private double position = 0;
    private double velocity = 0;

    public TrapezoidalMotionProfile(double maxVelocity, double maxAcceleration) {
        this.maxVelocity = maxVelocity;
        this.maxAcceleration = maxAcceleration;
    }

    public void setConstraints(double maxVelocity, double maxAcceleration) {
        this.maxVelocity = maxVelocity;
        this.maxAcceleration = maxAcceleration;
    }

    public void reset(double currentPosition, double currentVelocity) {
        this.position = currentPosition;
        this.velocity = currentVelocity;
    }

    public void reset(double currentPosition) {
        reset(currentPosition, 0);
    }

    /**
     * Updates the profiled position and velocity towards targetPosition for time step dtSec.
     *
     * @param targetPosition desired target position
     * @param dtSec delta time in seconds
     */
    public void update(double targetPosition, double dtSec) {
        if (dtSec <= 0) return;

        double distance = targetPosition - position;

        // Calculate maximum safe velocity to decelerate to target: v = sqrt(2 * a * |distance|)
        double maxDecelVelocity = Math.sqrt(2.0 * maxAcceleration * Math.abs(distance));
        double targetVelMagnitude = Math.min(maxVelocity, maxDecelVelocity);
        double targetVel = distance >= 0 ? targetVelMagnitude : -targetVelMagnitude;

        double velError = targetVel - velocity;
        double maxVelChange = maxAcceleration * dtSec;
        double velStep = Range.clip(velError, -maxVelChange, maxVelChange);

        double newVelocity = velocity + velStep;
        double newPosition = position + (velocity + newVelocity) / 2.0 * dtSec;

        // Snap to target if very close and almost stationary
        if (Math.abs(targetPosition - newPosition) < 1e-3 && Math.abs(newVelocity) < 1e-3) {
            newPosition = targetPosition;
            newVelocity = 0;
        }

        this.position = newPosition;
        this.velocity = newVelocity;
    }

    public double getPosition() {
        return position;
    }

    public double getVelocity() {
        return velocity;
    }

    public double getMaxVelocity() {
        return maxVelocity;
    }

    public double getMaxAcceleration() {
        return maxAcceleration;
    }
}
