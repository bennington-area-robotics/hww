package dev.cjomaa.hww.hardware.filters;

/**
 * Limits how fast a value can change, e.g. ramping motor power to avoid wheel slip, battery
 * brownouts and gear shock:
 * <pre>{@code
 * SlewRateLimiter ramp = new SlewRateLimiter(2, 4);   // 0 to full power in 0.5 s up, 0.25 s down
 * motor.setPower(ramp.compute(targetPower));
 * }</pre>
 * Speeding up (moving away from 0) and slowing down (moving toward 0) can have different limits.
 * Reversing slows to 0 first, then speeds up the other way. Starts at 0; use {@link #reset(double)}
 * to start elsewhere. Based on time between calls; calls within 0.1 ms of each other don't change
 * the output.
 */
public class SlewRateLimiter implements DataFilter {
    private static final double SAME_LOOP_SECONDS = 1e-4;

    private final double speedUpPerSecond;
    private final double slowDownPerSecond;
    private double output;
    private long lastTimeNanos;
    private boolean hasTime;

    /** @param ratePerSecond the most the value may change per second, either way. */
    public SlewRateLimiter(double ratePerSecond) {
        this(ratePerSecond, ratePerSecond);
    }

    /**
     * @param speedUpPerSecond  the most the value may move away from 0 per second
     * @param slowDownPerSecond the most the value may move toward 0 per second; pass
     *                          {@code Double.POSITIVE_INFINITY} to allow instant stops
     */
    public SlewRateLimiter(double speedUpPerSecond, double slowDownPerSecond) {
        if (!Double.isFinite(speedUpPerSecond) || !(speedUpPerSecond > 0) || !(slowDownPerSecond > 0)) {
            throw new IllegalArgumentException("rates must be positive");
        }
        this.speedUpPerSecond = speedUpPerSecond;
        this.slowDownPerSecond = slowDownPerSecond;
    }

    @Override
    public double compute(double target) {
        if (!Double.isFinite(target)) {
            return output;
        }
        long now = nanoTime();
        if (!hasTime) {
            lastTimeNanos = now;
            hasTime = true;
            return output;
        }
        double dt = (now - lastTimeNanos) / 1e9;
        if (dt < SAME_LOOP_SECONDS) {
            return output;
        }
        lastTimeNanos = now;

        boolean reversing = output != 0 && Math.signum(target) != Math.signum(output);
        boolean speedingUp = !reversing && Math.abs(target) > Math.abs(output);
        double maxStep = (speedingUp ? speedUpPerSecond : slowDownPerSecond) * dt;
        double next = output + Math.max(-maxStep, Math.min(maxStep, target - output));
        if (reversing && Math.signum(next) != Math.signum(output)) {
            next = 0; // stop at 0 this step; speeding up the other way is limited from the next one
        }
        output = next;
        return output;
    }

    /** @return the current limited value. */
    public double getOutput() {
        return output;
    }

    /** Starts again from 0. */
    @Override
    public void reset() {
        reset(0);
    }

    /** Starts again from {@code value}, e.g. the power a motor is already running at. */
    public void reset(double value) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException("value must be finite, got " + value);
        }
        output = value;
        hasTime = false;
    }

    /** Current time; overridable so the limiter can be tested without sleeping. */
    protected long nanoTime() {
        return System.nanoTime();
    }
}
