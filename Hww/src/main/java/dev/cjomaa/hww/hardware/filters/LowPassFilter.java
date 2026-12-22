package dev.cjomaa.hww.hardware.filters;

/**
 * Smooths a noisy signal. After a sudden change, about 63% of it comes through within one time
 * constant and nearly all of it within three. Based on time between calls, so it behaves the same
 * at any loop speed; calls within 0.1 ms of each other don't change the output.
 */
public class LowPassFilter implements DataFilter {
    private static final double SAME_LOOP_SECONDS = 1e-4;

    private final double timeConstantSeconds;
    private double output;
    private long lastTimeNanos;
    private boolean hasSample;

    /** @param timeConstantSeconds larger is smoother but slower to follow changes, e.g. 0.05. */
    public LowPassFilter(double timeConstantSeconds) {
        if (!Double.isFinite(timeConstantSeconds) || !(timeConstantSeconds >= 0)) {
            throw new IllegalArgumentException(
                    "timeConstantSeconds must be finite and 0 or more, not " + timeConstantSeconds);
        }
        this.timeConstantSeconds = timeConstantSeconds;
    }

    @Override
    public double compute(double value) {
        if (!Double.isFinite(value)) {
            return hasSample ? output : Double.NaN;
        }
        long now = nanoTime();
        if (!hasSample) {
            output = value;
            lastTimeNanos = now;
            hasSample = true;
            return output;
        }
        double dt = (now - lastTimeNanos) / 1e9;
        if (dt < SAME_LOOP_SECONDS) {
            return output;
        }
        double alpha = dt / (timeConstantSeconds + dt);
        output += alpha * (value - output);
        lastTimeNanos = now;
        return output;
    }

    @Override
    public void reset() {
        hasSample = false;
    }

    /** Current time; overridable so the filter can be tested without sleeping. */
    protected long nanoTime() {
        return System.nanoTime();
    }
}
