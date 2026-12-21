package dev.cjomaa.hww.hardware;

import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.hardware.controllers.VelocityControlAlgorithm;
import dev.cjomaa.hww.hardware.filters.SlewRateLimiter;

import java.util.List;
import java.util.Objects;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;

/**
 * Regulates speed in mechanism units such as RPM or inches per second. {@code motor.velocityControl()}
 * creates the builder. Building the control reserves the motor and selects {@code RUN_WITHOUT_ENCODER}. The
 * motor's direction setting applies to both power and encoder readings.
 * <pre>{@code
 * VelocityControl flywheel = hardware.motor("shooter").velocityControl()
 *         .unitsPerTick(Gearing.encoder(28).rpmPerTick())   // RPM
 *         .controller(VelocityPID.builder().kP(0.0005).kV(0.00042).kS(0.03).build())
 *         .maxAcceleration(3000)                          // RPM per second
 *         .referenceVoltage(12.5)                         // output scaled against the battery
 *         .tolerance(100)
 *         .build();
 *
 * flywheel.setTarget(3000);
 * if (!flywheel.isBusy()) { ... }   // up to speed
 * }</pre>
 * After the first {@link #setTarget}, {@link Hardware} calculates and applies power at the end of each init
 * and active loop. {@link #stop()} sets a zero-speed target. {@link #disable()} immediately cuts power.
 */
public final class VelocityControl implements Updatable {
    private final DoubleConsumer output;
    private final DoubleSupplier rawVelocity;
    private final double unitsPerTick;
    private final double resolution;
    private final VelocityControlAlgorithm controller;
    private final double tolerance;
    private final SlewRateLimiter ramp;
    private final double referenceVolts;
    private final DoubleSupplier batteryVolts;

    private boolean enabled = true;
    private boolean hasTarget;
    private double target;
    private double command;
    private double power;

    private VelocityControl(Builder builder) {
        this.output = builder.output;
        this.rawVelocity = builder.rawVelocity;
        this.unitsPerTick = builder.unitsPerTick;
        this.resolution = ControlResolution.of(builder.sourceStep, builder.unitsPerTick);
        this.controller = builder.controller;
        this.referenceVolts = builder.referenceVolts;
        this.batteryVolts = builder.batteryVolts;
        this.tolerance = builder.tolerance;
        this.ramp = builder.maxAcceleration > 0
                ? new TimedSlewRateLimiter(builder.maxAcceleration, builder.clock)
                : null;
    }

    /** Sets the speed to hold, in mechanism units. */
    public void setTarget(double target) {
        if (!Double.isFinite(target)) {
            throw new IllegalArgumentException("Target must be finite, got " + target);
        }
        if (!hasTarget && ramp != null) {
            double velocity = getVelocity();
            ramp.reset(Double.isFinite(velocity) ? velocity : 0);
            command = ramp.getOutput();
        } else if (ramp == null) {
            command = target;
        }
        this.target = target;
        this.hasTarget = true;
    }

    /** Sets the target speed to zero. The controller remains active and applies any configured ramp. */
    public void stop() {
        setTarget(0);
    }

    /**
     * @return a command that requires this control and sets the target to {@code speed} at start. It
     * finishes when {@link #isBusy()} becomes false. Ending or canceling the command leaves the target in
     * effect.
     */
    public Command spinUpTo(double speed) {
        return Command.build()
                .onStart(() -> setTarget(speed))
                .doneWhen(() -> !isBusy())
                .requires(this);
    }

    /**
     * @return a command equivalent to {@code spinUpTo(0)}. It requires this control and uses the same speed
     * tolerance for completion.
     */
    public Command spinDown() {
        return spinUpTo(0);
    }

    /** @return the speed being held; NaN before the first target. */
    public double getTarget() {
        return hasTarget ? target : Double.NaN;
    }

    /** @return the current speed setpoint, which can differ from the final target during a ramp */
    public double getCommandedVelocity() {
        return hasTarget ? command : Double.NaN;
    }

    /** @return the current speed, in mechanism units. */
    public double getVelocity() {
        return rawVelocity.getAsDouble() * unitsPerTick;
    }

    /**
     * @return the smallest change in speed this control can measure, in mechanism units. A motor's speed
     * reading moves in steps of 20 ticks per second, which is about 43 RPM for a 28-tick encoder. For an
     * averaged {@link MotorGroup} the step is divided by the number of motors. NaN when the speed comes
     * from another source, such as {@code motor.velocityControl(source)} or a CR servo's sensor, because
     * the control doesn't know that source's step.
     */
    public double getResolution() {
        return resolution;
    }

    /**
     * @return true while enabled with a target and the measured speed differs from the final target by more
     * than the configured tolerance
     */
    public boolean isBusy() {
        return enabled && hasTarget && ControlResolution.outsideTolerance(target - getVelocity(), tolerance, target);
    }

    /** @return the power sent on the last update. */
    public double getPower() {
        return power;
    }

    public VelocityControlAlgorithm getController() {
        return controller;
    }

    /** Stops driving the mechanism and sets its power to 0, letting it coast or brake per its zero-power behavior. */
    public void disable() {
        enabled = false;
        power = 0;
        output.accept(0);
    }

    /** Resumes holding the target, ramping from the current speed. */
    public void enable() {
        if (enabled) {
            return;
        }
        enabled = true;
        controller.reset();
        if (ramp != null) {
            double velocity = getVelocity();
            ramp.reset(Double.isFinite(velocity) ? velocity : 0);
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    /** {@link Hardware} calls this once per loop; call it yourself only if the control wasn't built from Hardware. */
    @Override
    public void update() {
        if (!enabled || !hasTarget) {
            return;
        }
        command = ramp != null ? ramp.compute(target) : target;
        power = BatteryMonitor.compensate(controller.calculate(command, getVelocity()),
                referenceVolts, referenceVolts > 0 ? batteryVolts.getAsDouble() : Double.NaN);
        output.accept(power);
    }

    /** A slew limiter on the control's clock, so tests can step time. */
    private static final class TimedSlewRateLimiter extends SlewRateLimiter {
        private final LongSupplier clock;

        TimedSlewRateLimiter(double rate, LongSupplier clock) {
            super(rate);
            this.clock = clock;
        }

        @Override
        protected long nanoTime() {
            return clock.getAsLong();
        }
    }

    /** Settings for a {@link VelocityControl}; start from {@code motor.velocityControl()}. */
    public static final class Builder {
        private final List<? extends Device> devices;
        private final DoubleConsumer output;
        private final DoubleSupplier rawVelocity;
        private final double sourceStep;
        private final Runnable prepare;
        private double unitsPerTick = 1;
        private VelocityControlAlgorithm controller;
        private double tolerance = Double.NaN;
        private double maxAcceleration;
        private LongSupplier clock = System::nanoTime;
        private double referenceVolts;
        private DoubleSupplier batteryVolts;

        /**
         * @param sourceStep the smallest change {@code rawVelocity} can show, or
         * {@link ControlResolution#UNKNOWN}
         */
        Builder(List<? extends Device> devices, DoubleConsumer output, DoubleSupplier rawVelocity,
                double sourceStep, Runnable prepare) {
            this.devices = devices;
            this.output = output;
            this.rawVelocity = rawVelocity;
            this.sourceStep = sourceStep;
            this.prepare = prepare;
        }

        /**
         * Sets the conversion from sensor speed to mechanism speed. The default is 1. For example,
         * {@code Gearing.encoder(28).rpmPerTick()} converts ticks per second to RPM for a 28-tick encoder.
         */
        public Builder unitsPerTick(double unitsPerTick) {
            if (!Double.isFinite(unitsPerTick) || !(unitsPerTick > 0)) {
                throw new IllegalArgumentException(
                        "unitsPerTick must be positive and finite, not " + unitsPerTick
                                + ". Reverse the motor or encoder direction instead.");
            }
            this.unitsPerTick = unitsPerTick;
            return this;
        }

        /** The algorithm that turns target and speed into power, e.g. a {@code VelocityPID}. Required. */
        public Builder controller(VelocityControlAlgorithm controller) {
            this.controller = Objects.requireNonNull(controller, "controller");
            return this;
        }

        /**
         * Sets the maximum absolute speed error for {@link #isBusy()} to report that the target has been
         * reached. Required, in the same units as the target.
         * <p>
         * The speed reading moves in steps of {@link VelocityControl#getResolution()}, so a target can sit
         * half a step from the nearest reading. {@link #build()} throws if the tolerance is below half a step.
         * With a tolerance of one step or more, both readings next to the target count as reached, so a
         * speed that flickers between them stays within tolerance.
         */
        public Builder tolerance(double tolerance) {
            if (!Double.isFinite(tolerance) || !(tolerance >= 0)) {
                throw new IllegalArgumentException("tolerance must be finite and 0 or more, not " + tolerance);
            }
            this.tolerance = tolerance;
            return this;
        }

        /** Limits the rate of change of the speed setpoint in both directions, in speed units per second. */
        public Builder maxAcceleration(double maxAcceleration) {
            if (!Double.isFinite(maxAcceleration) || !(maxAcceleration > 0)) {
                throw new IllegalArgumentException(
                        "maxAcceleration must be positive and finite, not " + maxAcceleration);
            }
            this.maxAcceleration = maxAcceleration;
            return this;
        }

        /**
         * Scales the total controller output, including feedforward, by
         * {@code referenceVolts / batteryVolts} before clipping to [-1, 1]. If
         * {@link Hardware#getBatteryVoltage()} has no valid reading, the control skips scaling. Once output
         * reaches full power, compensation cannot offset further voltage drops.
         * <p>
         * For a new tune, choose a fixed reference before adjusting gains. For existing gains, use the
         * battery voltage measured during tuning.
         * @param referenceVolts reference voltage in volts, for example {@code 12.5}
         */
        public Builder referenceVoltage(double referenceVolts) {
            if (!(referenceVolts >= 6 && referenceVolts <= 20)) {
                throw new IllegalArgumentException(
                        "referenceVoltage is a battery voltage, e.g. 12.5, not " + referenceVolts);
            }
            this.referenceVolts = referenceVolts;
            return this;
        }

        /** For tests: where the battery voltage comes from. */
        Builder batteryVoltage(DoubleSupplier batteryVolts) {
            this.batteryVolts = batteryVolts;
            return this;
        }

        /** For tests: the clock used for ramping. */
        Builder clock(LongSupplier clock) {
            this.clock = clock;
            return this;
        }

        /**
         * @throws IllegalStateException if the controller or the tolerance is missing
         * @throws IllegalArgumentException if the tolerance is below half of
         * {@link VelocityControl#getResolution()}
         */
        public VelocityControl build() {
            if (controller == null) {
                throw new IllegalStateException(
                        "VelocityControl needs a controller, e.g. .controller(VelocityPID.builder()...build())");
            }
            if (Double.isNaN(tolerance)) {
                throw new IllegalStateException(
                        "VelocityControl needs a tolerance, so isBusy() knows when it's up to speed");
            }
            ControlResolution.checkTolerance("VelocityControl", "speed", tolerance,
                    ControlResolution.of(sourceStep, unitsPerTick));
            batteryVolts = PositionControl.batterySource(referenceVolts, batteryVolts, devices);
            Hardware owner = Device.claimForControl(devices);
            prepare.run();
            VelocityControl control = new VelocityControl(this);
            if (owner != null) {
                owner.register(control);
            }
            return control;
        }
    }
}
