package dev.cjomaa.hww.hardware.controllers;

import androidx.annotation.NonNull;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Plans motion to a stationary goal with speed and acceleration limits. Short moves can have a triangular
 * velocity profile with no cruise phase. If the initial velocity points away from the goal or exceeds the
 * speed limit, the profile brakes first. When the stopping distance exceeds the remaining travel, the
 * profile overshoots and returns to the goal.
 * <p>
 * Use consistent units for position, velocity, and acceleration, such as degrees, degrees per second, and
 * degrees per second squared.
 */
public final class TrapezoidProfile {
    private static final double EPSILON = 1e-9;

    private final List<Segment> segments = new ArrayList<>();
    private final double goal;
    private final double totalTime;

    /**
     * @param maxVelocity     top speed, positive
     * @param maxAcceleration top acceleration and deceleration, positive
     * @param startPosition   where the profile starts
     * @param startVelocity   how fast it is already moving at the start
     * @param goalPosition    where it should end up, stopped
     */
    public TrapezoidProfile(double maxVelocity, double maxAcceleration,
                            double startPosition, double startVelocity, double goalPosition) {
        if (!(maxVelocity > 0) || !(maxAcceleration > 0)
                || Double.isInfinite(maxVelocity) || Double.isInfinite(maxAcceleration)) {
            throw new IllegalArgumentException("maxVelocity and maxAcceleration must be positive and finite");
        }
        if (!Double.isFinite(startPosition) || !Double.isFinite(startVelocity) || !Double.isFinite(goalPosition)) {
            throw new IllegalArgumentException("startPosition, startVelocity, and goalPosition must be finite");
        }
        this.goal = goalPosition;
        plan(maxVelocity, maxAcceleration, startPosition, startVelocity, goalPosition);
        double time = 0;
        for (Segment segment : segments) {
            time += segment.duration;
        }
        this.totalTime = time;
    }

    /** @return position, velocity, and acceleration {@code t} seconds after the profile starts */
    public State sample(double t) {
        double start = 0;
        for (Segment segment : segments) {
            if (t < start + segment.duration) {
                double tau = Math.max(0, t - start);
                return new State(
                        segment.position + segment.velocity * tau + 0.5 * segment.acceleration * tau * tau,
                        segment.velocity + segment.acceleration * tau,
                        segment.acceleration);
            }
            start += segment.duration;
        }
        return new State(goal, 0, 0);
    }

    /** @return how long the profile takes, in seconds. */
    public double getTotalTime() {
        return totalTime;
    }

    public boolean isFinished(double t) {
        return t >= totalTime;
    }

    public double getGoal() {
        return goal;
    }

    private void plan(double vMax, double aMax, double x, double v, double goal) {
        for (int guard = 0; guard < 6; guard++) {
            double distance = goal - x;
            if (Math.abs(distance) < EPSILON && Math.abs(v) < EPSILON) {
                return;
            }
            double direction = Math.abs(distance) >= EPSILON ? Math.signum(distance) : -Math.signum(v);
            double speedToward = v * direction;

            if (speedToward < -EPSILON) {
                // Moving away from the goal: brake to a stop first.
                double t = -speedToward / aMax;
                x = add(x, v, direction * aMax, t);
                v = 0;
                continue;
            }
            if (speedToward > vMax + EPSILON) {
                // Faster than allowed: slow to the top speed.
                double t = (speedToward - vMax) / aMax;
                x = add(x, v, -direction * aMax, t);
                v = direction * vMax;
                continue;
            }
            double remaining = Math.abs(distance);
            double stoppingDistance = speedToward * speedToward / (2 * aMax);
            if (stoppingDistance > remaining + EPSILON) {
                // Can't stop in time: brake to a stop past the goal, then come back.
                double t = speedToward / aMax;
                x = add(x, v, -direction * aMax, t);
                v = 0;
                continue;
            }

            if (speedToward < 0) {
                speedToward = 0;
                v = 0;
            }
            double fullSpeedDistance = (2 * vMax * vMax - speedToward * speedToward) / (2 * aMax);
            if (fullSpeedDistance <= remaining) {
                double speedUp = Math.max(0, (vMax - speedToward) / aMax);
                double slowDown = vMax / aMax;
                double cruise = Math.max(0, (remaining - fullSpeedDistance) / vMax);
                x = add(x, v, direction * aMax, speedUp);
                v = direction * vMax;
                x = add(x, v, 0, cruise);
                add(x, v, -direction * aMax, slowDown);
            } else {
                double peak = Math.max(speedToward, Math.sqrt((2 * aMax * remaining + speedToward * speedToward) / 2));
                double speedUp = Math.max(0, (peak - speedToward) / aMax);
                double slowDown = peak / aMax;
                x = add(x, v, direction * aMax, speedUp);
                v = direction * peak;
                add(x, v, -direction * aMax, slowDown);
            }
            return;
        }
    }

    /** Appends a constant-acceleration segment and returns where it ends. */
    private double add(double position, double velocity, double acceleration, double duration) {
        if (duration > EPSILON) {
            segments.add(new Segment(position, velocity, acceleration, duration));
        }
        return position + velocity * duration + 0.5 * acceleration * duration * duration;
    }

    private static final class Segment {
        final double position, velocity, acceleration, duration;

        Segment(double position, double velocity, double acceleration, double duration) {
            this.position = position;
            this.velocity = velocity;
            this.acceleration = acceleration;
            this.duration = duration;
        }
    }

    /** A point along the profile. */
    public static final class State {
        private final double position, velocity, acceleration;

        public State(double position, double velocity, double acceleration) {
            this.position = position;
            this.velocity = velocity;
            this.acceleration = acceleration;
        }

        public double getPosition() {
            return position;
        }

        public double getVelocity() {
            return velocity;
        }

        public double getAcceleration() {
            return acceleration;
        }

        @NonNull
        @Override
        public String toString() {
            return String.format(Locale.US, "(pos=%.3f, vel=%.3f, acc=%.3f)", position, velocity, acceleration);
        }
    }
}
