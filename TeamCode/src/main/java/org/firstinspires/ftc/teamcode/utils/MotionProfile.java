
package org.firstinspires.ftc.teamcode.utils;

public class MotionProfile {

    private double position;
    private double velocity;
    private double maxVelocity;
    private double maxAcceleration;
    private long lastTime;

    public MotionProfile(double maxVelocity, double maxAcceleration) {
        this.maxVelocity = Math.max(1, maxVelocity);
        this.maxAcceleration = Math.max(1, maxAcceleration);
        lastTime = System.nanoTime();
    }

    public void reset(double position) {
        this.position = position;
        velocity = 0;
        lastTime = System.nanoTime();
    }

    public void setConstraints(double maxVelocity, double maxAcceleration) {
        this.maxVelocity = Math.max(1, maxVelocity);
        this.maxAcceleration = Math.max(1, maxAcceleration);
    }

    public void update(double targetPosition) {
        long now = System.nanoTime();
        double dt = (now - lastTime) * 1e-9;
        lastTime = now;

        if (dt <= 0) return;

        dt = Math.min(dt, 0.05);

        double error = targetPosition - position;
        double desiredVelocity = Math.signum(error)
                * Math.min(maxVelocity,
                Math.sqrt(2.0 * maxAcceleration * Math.abs(error)));

        double oldVelocity = velocity;
        double deltaVelocity = desiredVelocity - velocity;
        double maxDelta = maxAcceleration * dt;

        velocity += Math.max(-maxDelta, Math.min(maxDelta, deltaVelocity));

        double step = (oldVelocity + velocity) * 0.5 * dt;

        if (Math.abs(step) >= Math.abs(error)
                && Math.signum(step) == Math.signum(error)) {
            position = targetPosition;
            velocity = 0;
        } else {
            position += step;
        }
    }

    public double getPosition() {
        return position;
    }

    public double getVelocity() {
        return velocity;
    }
}
