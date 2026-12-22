package dev.cjomaa.hww.hardware.controllers;

import dev.cjomaa.hww.hardware.filters.DataFilter;

import java.util.Objects;
import java.util.function.DoubleSupplier;

/**
 * Velocity controller with PID feedback and speed feedforward. The feedforward terms {@code kV * target} and
 * {@code kS * sign(target)} depend on the requested speed. Additional feedforward functions contribute to
 * the same output. See {@link BasePIDController} for timing and integral limits.
 * <p>
 * {@code VelocityControl} evaluates speed tolerance separately. The following example calculates motor power
 * directly.
 * <pre>{@code
 * VelocityPID flywheel = VelocityPID.builder()
 *         .kP(0.0005).kV(0.00042).kS(0.03)
 *         .build();
 * motor.setPower(flywheel.calculate(targetTicksPerSec, motor.getVelocity()));
 * }</pre>
 */
public class VelocityPID extends BasePIDController implements VelocityControlAlgorithm {
    private double lastPosition;
    private long lastPositionNanos;
    private boolean hasLastPosition;
    private double currentVelocity;

    protected VelocityPID(DoubleSupplier kP, DoubleSupplier kI, DoubleSupplier kD,
                          Feedforward feedforward, double integralLimit, DataFilter derivativeFilter) {
        super(kP, kI, kD, feedforward, integralLimit, derivativeFilter);
    }

    /** Use when you have a velocity measurement, e.g. {@code motor.getVelocity()}. */
    @Override
    public double calculate(double targetVelocity, double measuredVelocity) {
        currentVelocity = measuredVelocity;
        return step(targetVelocity, measuredVelocity, targetVelocity - measuredVelocity, 0, 0);
    }

    /**
     * Use when you only have a position, e.g. a potentiometer: velocity is estimated from the
     * change in position per second between calls. The first call after construction or
     * {@link #reset()} assumes the mechanism is stopped.
     */
    public double calculateFromPosition(double targetVelocity, double position) {
        long now = nanoTime();
        if (!Double.isFinite(position) || !Double.isFinite(targetVelocity)) {
            return stepAt(now, targetVelocity, Double.NaN, Double.NaN, 0, 0, 0);
        }
        if (hasLastPosition) {
            double dt = (now - lastPositionNanos) / 1e9;
            if (dt >= SAME_LOOP_SECONDS) {
                currentVelocity = (position - lastPosition) / dt;
                lastPosition = position;
                lastPositionNanos = now;
            }
        } else {
            currentVelocity = 0;
            lastPosition = position;
            lastPositionNanos = now;
            hasLastPosition = true;
        }
        return stepAt(now, targetVelocity, currentVelocity, targetVelocity - currentVelocity, 0, 0, 0);
    }

    /** @return the velocity used in the last step, measured or estimated. */
    public double getCurrentVelocity() {
        return currentVelocity;
    }

    /** Also forgets the last position used by {@link #calculateFromPosition}. */
    @Override
    public void reset() {
        super.reset();
        hasLastPosition = false;
        currentVelocity = 0;
    }

    public static Builder builder() {
        return new Builder();
    }

    public static class Builder extends CoefficientBuilderBase<Builder> {
        private DoubleSupplier kV = () -> 0;
        private DoubleSupplier kS = () -> 0;

        private Builder() {
        }

        @Override
        protected Builder self() {
            return this;
        }

        /** Power per unit of target speed, e.g. per tick per second. */
        public Builder kV(double kV) {
            return kV(() -> kV);
        }

        public Builder kV(DoubleSupplier kV) {
            this.kV = Objects.requireNonNull(kV, "kV");
            return this;
        }

        /** Power to overcome friction, applied in the direction of the target speed. */
        public Builder kS(double kS) {
            return kS(() -> kS);
        }

        public Builder kS(DoubleSupplier kS) {
            this.kS = Objects.requireNonNull(kS, "kS");
            return this;
        }

        public VelocityPID build() {
            return new VelocityPID(kP, kI, kD, Feedforward.velocity(kV, kS).plus(feedforward), integralLimit,
                    derivativeFilter);
        }
    }
}
