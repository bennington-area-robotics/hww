package dev.cjomaa.hww.hardware;

import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;
import java.util.function.LongSupplier;

/**
 * Combines a relative position sensor and an absolute sensor in mechanism units for
 * {@code PositionControl.Builder.absolute}. The initial estimate comes from the absolute reading. Each
 * subsequent read adds the relative sensor's displacement, then applies a fraction of the difference between
 * the absolute reading and the estimate.
 * <p>
 * The correction weight depends on elapsed time since the previous read. An infinite time constant disables
 * correction after initialization.
 */
final class FusedPosition {
    private final DoubleSupplier relative;
    private final DoubleUnaryOperator absolute;
    private final double timeConstantSeconds;
    private final LongSupplier clock;

    private double startReference;
    private boolean started;
    private double estimate;
    private double lastRelative;
    private long lastNanos;
    private double disagreement;

    /**
     * @param relative            the relative sensor, in mechanism units.
     * @param absolute            given the current estimate, the absolute reading closest to it, in
     *                            mechanism units (so a wrapping sensor's seam never looks like a jump).
     * @param timeConstantSeconds how long the absolute sensor takes to correct about two thirds of a
     *                            gap; {@code Double.POSITIVE_INFINITY} for the starting position only.
     */
    FusedPosition(DoubleSupplier relative, DoubleUnaryOperator absolute, double timeConstantSeconds,
                  LongSupplier clock) {
        if (!(timeConstantSeconds > 0)) {
            throw new IllegalArgumentException("timeConstantSeconds must be positive");
        }
        this.relative = relative;
        this.absolute = absolute;
        this.timeConstantSeconds = timeConstantSeconds;
        this.clock = clock;
    }

    /**
     * Where the first absolute reading is matched to, for an absolute sensor that wraps: the middle
     * of the mechanism's travel (default 0). Starts over from the absolute sensor.
     */
    FusedPosition startNear(double reference) {
        startReference = reference;
        started = false;
        return this;
    }

    /** Starts over from the absolute sensor on the next read, e.g. after recalibrating it. */
    void reset() {
        started = false;
    }

    /** @return the combined position, in mechanism units. */
    double get() {
        long now = clock.getAsLong();
        double relativeNow = relative.getAsDouble();
        if (!started) {
            double absoluteInit = absolute.applyAsDouble(startReference);
            if (!Double.isFinite(relativeNow) || !Double.isFinite(absoluteInit)) {
                disagreement = Double.NaN;
                return Double.NaN;
            }
            estimate = absoluteInit;
            lastRelative = relativeNow;
            lastNanos = now;
            disagreement = 0;
            started = true;
            return estimate;
        }
        if (!Double.isFinite(relativeNow)) {
            return estimate;
        }
        estimate += relativeNow - lastRelative;
        lastRelative = relativeNow;
        double absoluteNow = absolute.applyAsDouble(estimate);
        double seconds = (now - lastNanos) / 1e9;
        lastNanos = now;
        if (!Double.isFinite(absoluteNow)) {
            disagreement = Double.NaN;
            return estimate;
        }
        disagreement = absoluteNow - estimate;
        if (seconds > 0) {
            estimate += (1 - Math.exp(-seconds / timeConstantSeconds)) * disagreement;
        }
        return estimate;
    }

    /**
     * @return the last absolute reading minus the estimated position before correction, in mechanism units
     */
    double getDisagreement() {
        return disagreement;
    }
}
