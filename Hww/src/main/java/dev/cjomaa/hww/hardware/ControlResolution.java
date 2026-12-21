package dev.cjomaa.hww.hardware;

import java.math.BigDecimal;
import java.math.MathContext;
import java.math.RoundingMode;

/**
 * The smallest change a control's reading can show, and the check that a tolerance isn't finer than the
 * reading. A reading moves in whole steps, so a target can sit up to half a step from the nearest value the
 * reading can take. With a tolerance below half a step, {@code isBusy()} would stay true for such a target.
 */
final class ControlResolution {
    /** The step of a motor's position reading: one encoder tick. */
    static final double MOTOR_POSITION_STEP = 1;

    /**
     * The step of a motor's speed reading, in ticks per second. The hub counts ticks over 50 ms, so one tick
     * more or less in that time is 20 ticks per second. {@link VelocityUnwrapper} relies on the same fact.
     */
    static final double MOTOR_VELOCITY_STEP = 20;

    /** The step isn't known, e.g. for a position that comes from a team's own supplier. */
    static final double UNKNOWN = Double.NaN;

    /** Relative rounding allowance shared by the builder and the arrival check. */
    private static final double ROUNDING_MARGIN = 1e-9;

    private static final int SIGNIFICANT_DIGITS = 4;

    private ControlResolution() {
    }

    /**
     * @param sourceStep the smallest change in the reading before scaling, or {@link #UNKNOWN}
     * @return that step in mechanism units, or NaN when it's unknown
     */
    static double of(double sourceStep, double unitsPerTick) {
        return sourceStep * Math.abs(unitsPerTick);
    }

    /**
     * At a half-step target, scaling the two adjacent readings can round both errors just above tolerance.
     * Allow the same margin as build(), plus one rounding step at the target for large encoder counts.
     * A zero tolerance on a custom reading still requires an exact match.
     */
    static boolean outsideTolerance(double error, double tolerance, double target) {
        if (!Double.isFinite(error)) {
            return true;
        }
        if (tolerance == 0 || !Double.isFinite(target)) {
            return Math.abs(error) > tolerance;
        }
        return Math.abs(error) * (1 - ROUNDING_MARGIN) > tolerance + Math.ulp(target);
    }

    /**
     * @param control the control's class name, for the message
     * @param reading what the control measures, {@code "position"} or {@code "speed"}
     * @param resolution the reading's step in mechanism units; NaN or infinite skips the check
     * @throws IllegalArgumentException if {@code tolerance} is below half of {@code resolution}
     */
    static void checkTolerance(String control, String reading, double tolerance, double resolution) {
        if (Double.isNaN(resolution) || Double.isInfinite(resolution)) {
            return;
        }
        double smallest = resolution / 2;
        if (tolerance >= smallest * (1 - ROUNDING_MARGIN)) {
            return;
        }
        throw new IllegalArgumentException(control + " tolerance " + plain(BigDecimal.valueOf(tolerance))
                + " is finer than the " + reading + " reading, which moves in steps of "
                + rounded(resolution, RoundingMode.HALF_UP) + ". Use a tolerance of at least "
                + rounded(smallest, RoundingMode.CEILING) + " (half a step).");
    }

    /** Rounds up for the smallest allowed tolerance, so that typing the printed number passes the check. */
    private static String rounded(double value, RoundingMode mode) {
        return plain(BigDecimal.valueOf(value).round(new MathContext(SIGNIFICANT_DIGITS, mode)));
    }

    private static String plain(BigDecimal value) {
        return value.signum() == 0 ? "0" : value.stripTrailingZeros().toPlainString();
    }
}
