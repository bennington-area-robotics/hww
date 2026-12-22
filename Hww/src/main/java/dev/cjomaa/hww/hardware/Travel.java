package dev.cjomaa.hww.hardware;

import androidx.annotation.NonNull;

/**
 * Maps a requested {@link PositionControl} target to a position the mechanism can reach. Angular travel
 * defaults to a 360° period. A period of 1 represents revolutions and {@code 2 * Math.PI} represents
 * radians.
 * <p>
 * {@link #continuous} and {@link #wrapped} retain the previous choice of turn when two routes have similar
 * lengths. This prevents changes in direction from small sensor or target fluctuations near a tie.
 * {@link #hysteresis} sets the switching margin, which defaults to 1/36 of a period (10°).
 */
public final class Travel {
    private enum Kind { FREE, CONTINUOUS, WRAPPED, CLAMPED }

    private static final double DEFAULT_HYSTERESIS_FRACTION = 1.0 / 36;

    private final Kind kind;
    private final double min, max, period;
    private final double hysteresis;

    private Travel(Kind kind, double min, double max, double period, double hysteresis) {
        this.kind = kind;
        this.min = min;
        this.max = max;
        this.period = period;
        this.hysteresis = hysteresis;
    }

    /** Uses the requested position directly, without limits or wrapping. This is the default. */
    public static Travel free() {
        return new Travel(Kind.FREE, 0, 0, 0, 0);
    }

    /** Allows unlimited rotation and initially selects the nearest equivalent angle in degrees. */
    public static Travel continuous() {
        return continuous(360);
    }

    /** {@link #continuous()} for positions that repeat every {@code period}. */
    public static Travel continuous(double period) {
        requirePositive(period);
        return new Travel(Kind.CONTINUOUS, 0, 0, period, period * DEFAULT_HYSTERESIS_FRACTION);
    }

    /**
     * Selects an equivalent angle within {@code [min, max]} degrees, initially choosing the one closest to
     * the current position. If no equivalent angle fits, the nearer endpoint by angular distance becomes the
     * target. For example, a request of 350° within [-270°, 270°] resolves to -10°. {@link #clamped} would
     * select 270°.
     */
    public static Travel wrapped(double min, double max) {
        return wrapped(min, max, 360);
    }

    /** {@link #wrapped(double, double)} for positions that repeat every {@code period}. */
    public static Travel wrapped(double min, double max, double period) {
        requireRange(min, max);
        requirePositive(period);
        return new Travel(Kind.WRAPPED, min, max, period, period * DEFAULT_HYSTERESIS_FRACTION);
    }

    /**
     * Moves within [min, max] and doesn't wrap, e.g. an arm or lift with hard stops: targets outside
     * the range are clamped to its nearest end.
     */
    public static Travel clamped(double min, double max) {
        requireRange(min, max);
        return new Travel(Kind.CLAMPED, min, max, 0, 0);
    }

    /**
     * Sets the minimum improvement in travel distance required to switch between equivalent targets or range
     * endpoints. The alternative must reduce the distance by more than this margin. The default is 1/36 of
     * the period. Zero permits switching for any reduction.
     * @return a copy with the specified margin
     */
    public Travel hysteresis(double margin) {
        if (kind != Kind.CONTINUOUS && kind != Kind.WRAPPED) {
            throw new IllegalStateException("hysteresis only applies to Travel.continuous() and Travel.wrapped(...)");
        }
        if (!Double.isFinite(margin) || !(margin >= 0)) {
            throw new IllegalArgumentException("margin must be finite and 0 or more, not " + margin);
        }
        return new Travel(kind, min, max, period, margin);
    }

    /** @return the target selected for {@code requested} from {@code current} without a previous target */
    double chooseTarget(double requested, double current) {
        return chooseTarget(requested, current, Double.NaN);
    }

    /**
     * @param previous the last selected target, or {@code NaN} for the first selection
     * @return the target selected for {@code requested} from {@code current} after applying travel limits
     * and hysteresis
     */
    double chooseTarget(double requested, double current, double previous) {
        if (!Double.isFinite(requested)) {
            return Double.NaN;
        }
        switch (kind) {
            case CONTINUOUS: {
                if (!Double.isFinite(current)) {
                    return Double.NaN;
                }
                double nearCurrent = current + wrap(requested - current);
                if (Double.isNaN(previous)) {
                    return nearCurrent;
                }
                return sticky(previous + wrap(requested - previous), nearCurrent, current);
            }
            case WRAPPED:
                return Double.isFinite(current) ? chooseWithinRange(requested, current, previous) : Double.NaN;
            case CLAMPED:
                return limitPosition(requested);
            default:
                return requested;
        }
    }

    /** Holding after a manual move must never pick an equivalent angle a whole turn away. */
    double limitPosition(double position) {
        return kind == Kind.CLAMPED || kind == Kind.WRAPPED
                ? Math.max(min, Math.min(max, position)) : position;
    }

    /** Positive power increases position. At either end, only allow power back into the range. */
    double manualPower(double power, double position) {
        if (kind != Kind.CLAMPED && kind != Kind.WRAPPED) {
            return power;
        }
        if (!Double.isFinite(position) || (position <= min && power < 0) || (position >= max && power > 0)) {
            return 0;
        }
        return power;
    }

    /**
     * For continuous travel, selects the nearest equivalent target when the position error exceeds half a
     * period plus the hysteresis margin. Otherwise retains {@code target}.
     */
    double reanchor(double target, double current) {
        if (kind != Kind.CONTINUOUS) {
            return target;
        }
        double error = target - current;
        return Math.abs(error) > period / 2 + hysteresis ? current + wrap(error) : target;
    }

    /** @return the error to correct, consistent with {@link #reanchor}. */
    double error(double target, double current) {
        return reanchor(target, current) - current;
    }

    boolean isContinuous() {
        return kind == Kind.CONTINUOUS;
    }

    private double chooseWithinRange(double requested, double current, double previous) {
        double minTurns = Math.ceil((min - requested) / period);
        double maxTurns = Math.floor((max - requested) / period);
        if (minTurns > maxTurns) {
            // No equivalent angle fits: go to whichever end of the range is closest to the target, round
            // the circle, but keep the end chosen last time unless the other is closer by the margin.
            double toMin = Math.abs(wrap(requested - min));
            double toMax = Math.abs(wrap(requested - max));
            if (!Double.isNaN(previous)) {
                boolean preferMin = Math.abs(previous - min) <= Math.abs(previous - max);
                double toPreferred = preferMin ? toMin : toMax;
                double toOther = preferMin ? toMax : toMin;
                boolean switchEnds = toOther < toPreferred - hysteresis;
                return preferMin != switchEnds ? min : max;
            }
            return toMin <= toMax ? min : max;
        }
        double nearCurrent = requested + clampTurns((current - requested) / period, minTurns, maxTurns) * period;
        if (Double.isNaN(previous)) {
            return nearCurrent;
        }
        double nearPrevious = requested + clampTurns((previous - requested) / period, minTurns, maxTurns) * period;
        return sticky(nearPrevious, nearCurrent, current);
    }

    /** @return {@code preferred} unless {@code alternative} is closer to {@code current} by more than the margin. */
    private double sticky(double preferred, double alternative, double current) {
        return Math.abs(alternative - current) < Math.abs(preferred - current) - hysteresis ? alternative : preferred;
    }

    private static double clampTurns(double turns, double minTurns, double maxTurns) {
        return Math.max(minTurns, Math.min(maxTurns, Math.round(turns)));
    }

    /** @return {@code value} shifted by whole periods into [-period/2, period/2). */
    private double wrap(double value) {
        return value - period * Math.floor((value + period / 2) / period);
    }

    private static void requirePositive(double period) {
        if (!Double.isFinite(period) || !(period > 0)) {
            throw new IllegalArgumentException("period must be positive and finite, not " + period);
        }
    }

    private static void requireRange(double min, double max) {
        if (!Double.isFinite(min) || !Double.isFinite(max) || !(max > min)) {
            throw new IllegalArgumentException(
                    "max must be greater than min and both finite, got [" + min + ", " + max + "]");
        }
    }

    @NonNull
    @Override
    public String toString() {
        switch (kind) {
            case CONTINUOUS:
                return "continuous(" + period + ").hysteresis(" + hysteresis + ")";
            case WRAPPED:
                return "wrapped(" + min + ", " + max + ", " + period + ").hysteresis(" + hysteresis + ")";
            case CLAMPED:
                return "clamped(" + min + ", " + max + ")";
            default:
                return "free";
        }
    }
}
