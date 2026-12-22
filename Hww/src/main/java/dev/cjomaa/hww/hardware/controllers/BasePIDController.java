package dev.cjomaa.hww.hardware.controllers;

import dev.cjomaa.hww.hardware.filters.DataFilter;

import java.util.function.DoubleSupplier;

/**
 * Shared PID calculations for {@link PID} and {@link VelocityPID}. Each step uses elapsed seconds to
 * accumulate {@code kI * error * dt} and compute the derivative from the rate of change of error. The
 * integral contribution is limited to ±{@code integralLimit} (default 1). An optional filter smooths the
 * error rate before multiplication by {@code kD}.
 * <p>
 * The first step after construction or {@link #reset()} applies only proportional, static, and feedforward
 * terms. Calls less than 0.1 ms apart do not advance the integral or derivative. The mechanism control
 * evaluates arrival using its own tolerance.
 */
public abstract class BasePIDController {
    static final double SAME_LOOP_SECONDS = 1e-4;
    private static final double MAX_DT_SECONDS = 0.1;

    private final DoubleSupplier kP, kI, kD;
    private final Feedforward feedforward;
    private final double integralLimit;
    private final DataFilter derivativeFilter;

    private double integral;
    private double lastMeasured;
    private long lastTimeNanos;
    private boolean hasLastSample;

    protected double result, pResult, iResult, dResult, sResult, fResult;

    protected BasePIDController(DoubleSupplier kP, DoubleSupplier kI, DoubleSupplier kD,
                                Feedforward feedforward, double integralLimit, DataFilter derivativeFilter) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.feedforward = feedforward == null ? Feedforward.NONE : feedforward;
        this.integralLimit = Math.abs(integralLimit);
        this.derivativeFilter = derivativeFilter == null ? DataFilter.NONE : derivativeFilter;
    }

    /**
     * Clears accumulated error and sample history. Reset before resuming control after a pause or manual
     * movement.
     */
    public void reset() {
        integral = 0;
        lastMeasured = 0;
        hasLastSample = false;
        derivativeFilter.reset();
    }

    /**
     * Runs one control step.
     *
     * @param error      target minus measured, adjusted by the subclass if needed (e.g. wrapped)
     * @param staticTerm extra power toward the target outside the deadband (PID's kS)
     * @param deadband   within this distance of the target, P, D, and kS turn off and integral stops growing
     * @return the output, also available from {@link #result()}
     */
    protected double step(double target, double measured, double error, double staticTerm, double deadband) {
        return stepAt(nanoTime(), target, measured, error, staticTerm, deadband, 0);
    }

    /** Runs one control step with measurement wrap period {@code period} (0 for non-wrapping). */
    protected double step(double target, double measured, double error, double staticTerm, double deadband,
                          double period) {
        return stepAt(nanoTime(), target, measured, error, staticTerm, deadband, period);
    }

    double stepAt(long now, double target, double measured, double error, double staticTerm, double deadband,
                  double period) {
        if (!Double.isFinite(target) || !Double.isFinite(measured) || !Double.isFinite(error)) {
            pResult = 0;
            iResult = 0;
            dResult = 0;
            sResult = 0;
            fResult = 0;
            result = 0;
            return 0;
        }
        double rawDt = hasLastSample ? (now - lastTimeNanos) / 1e9 : 0;
        boolean timeElapsed = hasLastSample && rawDt >= SAME_LOOP_SECONDS;
        double dt = Math.min(rawDt, MAX_DT_SECONDS);
        boolean active = Math.abs(error) > deadband;

        double f = finiteOrZero(feedforward.calculate(target, measured));
        double p = 0, d = 0, s = 0;
        double filteredRate = 0;
        if (timeElapsed) {
            double deltaMeasured = period > 0 ? wrapDelta(measured - lastMeasured, period) : (measured - lastMeasured);
            filteredRate = finiteOrZero(derivativeFilter.compute(-deltaMeasured / rawDt));
        }

        if (active) {
            p = finiteOrZero(kP.getAsDouble() * error);
            if (timeElapsed) {
                d = finiteOrZero(kD.getAsDouble() * filteredRate);
            } else if (hasLastSample) {
                d = dResult;
            }
            s = finiteOrZero(staticTerm);
            if (timeElapsed) {
                double nonIntegral = p + d + s + f;
                double kiTerm = finiteOrZero(kI.getAsDouble() * error * dt);
                double candidate = clamp(integral + kiTerm, integralLimit);
                double unclamped = nonIntegral + candidate;
                if (unclamped > 1.0 && kiTerm > 0) {
                    double headroom = Math.max(integral, Math.min(integralLimit, 1.0 - nonIntegral));
                    integral = clamp(headroom, integralLimit);
                } else if (unclamped < -1.0 && kiTerm < 0) {
                    double headroom = Math.min(integral, Math.max(-integralLimit, -1.0 - nonIntegral));
                    integral = clamp(headroom, integralLimit);
                } else {
                    integral = candidate;
                }
            }
        }
        double i = integral;

        if (!hasLastSample || timeElapsed) {
            lastMeasured = measured;
            lastTimeNanos = now;
        }
        hasLastSample = true;

        pResult = p;
        iResult = i;
        dResult = d;
        sResult = s;
        fResult = f;
        result = p + i + d + s + f;
        return result;
    }

    /** Returns the time used to calculate the interval between samples. Tests can override the clock. */
    protected long nanoTime() {
        return System.nanoTime();
    }

    private static double wrapDelta(double delta, double period) {
        return delta - period * Math.floor((delta + period / 2) / period);
    }

    private static double finiteOrZero(double value) {
        return Double.isFinite(value) ? value : 0;
    }

    private static double clamp(double value, double limit) {
        if (!Double.isFinite(value)) {
            return 0;
        }
        return Math.max(-limit, Math.min(limit, value));
    }

    /** @return the output from the last step. */
    public double result() {
        return result;
    }

    public double pResult() {
        return pResult;
    }

    public double iResult() {
        return iResult;
    }

    public double dResult() {
        return dResult;
    }

    /** @return the static-friction term from the last step (always 0 for {@link VelocityPID}). */
    public double sResult() {
        return sResult;
    }

    /** @return the feedforward term from the last step. */
    public double fResult() {
        return fResult;
    }
}
