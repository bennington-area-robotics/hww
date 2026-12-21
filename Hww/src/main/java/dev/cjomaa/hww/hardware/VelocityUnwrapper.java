package dev.cjomaa.hww.hardware;

import java.util.function.LongSupplier;

/**
 * Undoes the wrap in a hub's velocity readings. The hub sends velocity as a 16-bit number, so above
 * 32,767 ticks/s (about 240 RPM on an 8192-count Through Bore) the reading is off by a multiple of
 * 65,536. The hub measures over 50 ms, so real velocities are always multiples of 20 ticks/s, and
 * since 65,536 leaves 16 over a multiple of 20, the low bits give the number of wraps modulo 5. A
 * speed estimate from position changes picks the rest, so it only has to be within about 160,000
 * ticks/s of the truth. Below 32,767 ticks/s the reading comes back unchanged.
 * <p>
 * Positions and velocities must be in one frame that never jumps ({@link SmartMotor}'s continuous
 * count, in the hub's own direction), so direction changes and encoder resets aren't taken for speed.
 */
final class VelocityUnwrapper {
    private static final int WRAP = 0x10000;
    private static final double FIVE_WRAPS = 5.0 * WRAP;
    private static final long STATIONARY_WINDOW_NANOS = 50_000_000L;

    private final LongSupplier clock;
    private final double[] estimates = new double[3];
    private int next;
    private int count;
    private boolean started;
    private int lastPosition;
    private long lastNanos;

    VelocityUnwrapper(LongSupplier nanoClock) {
        this.clock = nanoClock;
    }

    /** Records the current position before {@link #correct} processes velocity for the same loop. */
    void observe(int position) {
        long now = clock.getAsLong();
        if (!started) {
            // The first reading has nothing to compare with: the count may be anything left over
            // from an earlier opmode, and a jump from 0 to it isn't a speed.
            started = true;
        } else if (position != lastPosition && now > lastNanos) {
            record((position - lastPosition) / ((now - lastNanos) / 1e9));
        } else if (now - lastNanos >= STATIONARY_WINDOW_NANOS) {
            // No tick change over a full 50 ms hub window means speed is well below one wrap.
            record(0);
        } else {
            return;
        }
        lastPosition = position;
        lastNanos = now;
    }

    private void record(double speed) {
        estimates[next] = speed;
        next = (next + 1) % estimates.length;
        count = Math.min(count + 1, estimates.length);
    }

    /** @return the reported velocity corrected for signed 16-bit overflow */
    double correct(double reported) {
        int low = (int) reported & 0xFFFF;
        long value = low + (long) (low % 20 / 4) * WRAP;
        value += Math.round((estimate() - value) / FIVE_WRAPS) * 5L * WRAP;
        return value;
    }

    /**
     * Estimates velocity from the median of the last three position-based estimates to reject isolated
     * outliers. With fewer samples, uses their mean or zero if none exist. Initial speeds above about
     * 160,000 ticks/s can produce an incorrect first reading.
     */
    private double estimate() {
        double a = estimates[0], b = estimates[1], c = estimates[2];
        switch (count) {
            case 0:
                return 0;
            case 1:
                return a;
            case 2:
                return (a + b) / 2;
            default:
                return Math.max(Math.min(a, b), Math.min(Math.max(a, b), c));
        }
    }
}
