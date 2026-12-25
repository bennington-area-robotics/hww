package dev.cjomaa.hww.hardware.controllers;

import dev.cjomaa.hww.hardware.filters.DataFilter;

import java.util.function.DoubleSupplier;

/**
 * Position controller with proportional, integral, derivative, static friction, and feedforward terms.
 * Outside the {@link Builder#deadband(double) deadband}, {@code kS} adds power in the direction of the
 * position error. Inside it, only feedforward contributes to output and the integral stops accumulating. A
 * deadband prevents small errors from repeatedly reversing the static friction term.
 * <p>
 * {@code PositionControl} evaluates arrival using its own tolerance. See {@link BasePIDController} for
 * timing and integral limits. The following example calculates motor power directly.
 * <pre>{@code
 * PID armPID = PID.builder()
 *         .kP(0.02).kD(0.001).kS(0.05)
 *         .feedforward(Feedforward.arm(0.15))
 *         .deadband(0.5)
 *         .build();
 * motor.setPower(armPID.calculate(targetDegrees, currentDegrees));
 * }</pre>
 */
public class PID extends BasePIDController implements PositionControlAlgorithm {
    private final DoubleSupplier kS;
    private final double deadband;
    private final double period;
    private final double wrapHysteresis;
    private double previousError;
    private boolean hasPreviousError;

    protected PID(DoubleSupplier kP, DoubleSupplier kI, DoubleSupplier kD, DoubleSupplier kS,
                  Feedforward feedforward, double integralLimit, DataFilter derivativeFilter,
                  double deadband, double period, double wrapHysteresis) {
        super(kP, kI, kD, feedforward, integralLimit, derivativeFilter);
        this.kS = kS;
        this.deadband = deadband;
        this.period = period;
        this.wrapHysteresis = wrapHysteresis;
    }

    @Override
    public double calculate(double target, double measured) {
        double error = wrap(target - measured);
        return step(target, measured, error, kS.getAsDouble() * Math.signum(error), deadband);
    }

    @Override
    public void reset() {
        super.reset();
        hasPreviousError = false;
    }

    /**
     * Selects the shortest signed error for continuous positions, retaining the previous direction near half
     * a turn until the alternative is shorter by more than the hysteresis margin.
     */
    private double wrap(double error) {
        if (period <= 0) {
            return error;
        }
        double wrapped = error - period * Math.floor((error + period / 2) / period);
        if (hasPreviousError && wrapped != 0 && Math.signum(wrapped) != Math.signum(previousError)) {
            double otherWay = wrapped - Math.signum(wrapped) * period;
            if (Math.abs(otherWay) <= Math.abs(wrapped) + wrapHysteresis) {
                wrapped = otherWay;
            }
        }
        previousError = wrapped;
        hasPreviousError = true;
        return wrapped;
    }

    public static Builder builder() {
        return new Builder();
    }

    public static class Builder {
        private DoubleSupplier kP = () -> 0;
        private DoubleSupplier kI = () -> 0;
        private DoubleSupplier kD = () -> 0;
        private DoubleSupplier kS = () -> 0;
        private Feedforward feedforward = Feedforward.NONE;
        private double integralLimit = 1;
        private DataFilter derivativeFilter = DataFilter.NONE;
        private double deadband;
        private double period;
        private double wrapHysteresis = Double.NaN;

        private Builder() {
        }

        /** Power per unit of error. */
        public Builder kP(double kP) {
            return kP(() -> kP);
        }

        public Builder kP(DoubleSupplier kP) {
            this.kP = kP;
            return this;
        }

        /** Power per unit of error × seconds. */
        public Builder kI(double kI) {
            return kI(() -> kI);
        }

        public Builder kI(DoubleSupplier kI) {
            this.kI = kI;
            return this;
        }

        /** Power per unit of error change per second. */
        public Builder kD(double kD) {
            return kD(() -> kD);
        }

        public Builder kD(DoubleSupplier kD) {
            this.kD = kD;
            return this;
        }

        /** Adds output from a model of the mechanism; calling more than once sums the terms. */
        public Builder feedforward(Feedforward feedforward) {
            this.feedforward = this.feedforward == Feedforward.NONE ? feedforward : this.feedforward.plus(feedforward);
            return this;
        }

        /** Smooths error rate before kD is applied, for noisy sensors such as potentiometers. */
        public Builder derivativeFilter(DataFilter derivativeFilter) {
            this.derivativeFilter = derivativeFilter;
            return this;
        }

        /** Largest power the integral term may contribute, either way. Defaults to 1. */
        public Builder integralLimit(double integralLimit) {
            this.integralLimit = integralLimit;
            return this;
        }

        /** Power to overcome friction, applied toward the target while outside the deadband. */
        public Builder kS(double kS) {
            return kS(() -> kS);
        }

        public Builder kS(DoubleSupplier kS) {
            this.kS = kS;
            return this;
        }

        /**
         * Sets the maximum absolute error for feedforward-only output. The default is zero. A deadband wider
         * than the position tolerance can stop correction before the control reports arrival.
         */
        public Builder deadband(double deadband) {
            this.deadband = deadband;
            return this;
        }

        /**
         * Treats positions as angles repeating every 360°. For example, the initial error from 170° to -170°
         * is +20°. Near half a turn, the controller retains its previous direction until the other route is
         * shorter by more than the {@link #hysteresis} margin (10° by default). Use this for direct heading
         * control. For {@code PositionControl}, configure {@code Travel.continuous()}.
         */
        public Builder continuous() {
            return continuous(360);
        }

        /** {@link #continuous()} for positions that repeat every {@code period}, e.g. {@code 2 * Math.PI}. */
        public Builder continuous(double period) {
            if (!(period > 0)) {
                throw new IllegalArgumentException("period must be positive");
            }
            this.period = period;
            return this;
        }

        /**
         * Sets the distance advantage required to reverse direction near half a turn, in position units. The
         * default is 1/36 of the period. A value of zero selects the shorter route whenever lengths differ.
         */
        public Builder hysteresis(double margin) {
            if (!(margin >= 0)) {
                throw new IllegalArgumentException("margin must be 0 or more");
            }
            this.wrapHysteresis = margin;
            return this;
        }

        public PID build() {
            if (!Double.isNaN(wrapHysteresis) && period <= 0) {
                throw new IllegalStateException("hysteresis only applies with continuous()");
            }
            double margin = Double.isNaN(wrapHysteresis) ? period / 36 : wrapHysteresis;
            return new PID(kP, kI, kD, kS, feedforward, integralLimit, derivativeFilter, deadband, period, margin);
        }
    }
}
