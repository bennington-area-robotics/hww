package dev.cjomaa.hww.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.Collections;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Regulates one motor's speed with the hub's {@code RUN_USING_ENCODER} loop. Building the control reserves
 * the motor. After the first {@link #setTarget}, HWW sends changes to the hub at the end of the loop.
 */
public final class HubVelocityControl implements Updatable {
    /** The fastest target the hub's velocity loop accepts, in encoder ticks per second. */
    public static final int MAX_TICKS_PER_SECOND = 32767;

    private final SmartMotor motor;
    private final DcMotorEx raw;
    private final double unitsPerTick;
    private final double tolerance;
    private final HubGains gains;

    private boolean enabled = true;
    private boolean hasTarget;
    private double target;
    private boolean running;
    private int sentTicks;

    private HubVelocityControl(Builder builder) {
        this.motor = builder.motor;
        this.raw = builder.motor.getRaw();
        this.unitsPerTick = builder.unitsPerTick;
        this.tolerance = builder.tolerance;
        this.gains = new HubGains(motor.getName(), null, builder.p, builder.i, builder.d, builder.f);
    }

    /**
     * Sets the speed to hold, in mechanism units.
     *
     * @throws IllegalArgumentException if that's faster than the hub accepts
     */
    public void setTarget(double target) {
        double ticks = target / unitsPerTick;
        if (!(Math.abs(ticks) <= MAX_TICKS_PER_SECOND)) {
            throw new IllegalArgumentException(String.format(Locale.US,
                    "%s: a target of %.1f is %.0f ticks/s, but the hub's velocity loop tops out at %,d ticks/s "
                            + "(about 240 RPM on an 8192-count Through Bore). Use velocityControl() for this speed.",
                    motor.getName(), target, ticks, MAX_TICKS_PER_SECOND));
        }
        this.target = target;
        this.hasTarget = true;
    }

    /** Slows to a stop under the hub's control; the mechanism is driven toward 0. */
    public void stop() {
        setTarget(0);
    }

    /** @return the speed being held; NaN before the first target. */
    public double getTarget() {
        return hasTarget ? target : Double.NaN;
    }

    /** @return this loop's speed, in mechanism units. */
    public double getVelocity() {
        return motor.getVelocity() * unitsPerTick;
    }

    /**
     * @return the smallest change in speed this control can measure, in mechanism units. A motor's speed
     * reading moves in steps of 20 ticks per second, which is about 43 RPM for a 28-tick encoder.
     */
    public double getResolution() {
        return ControlResolution.of(ControlResolution.MOTOR_VELOCITY_STEP, unitsPerTick);
    }

    /** @return true until within the tolerance of the target. False when disabled or before the first target. */
    public boolean isBusy() {
        return enabled && hasTarget && ControlResolution.outsideTolerance(target - getVelocity(), tolerance, target);
    }

    /** Stops driving the mechanism and sets its power to 0, letting it coast or brake per the motor's setting. */
    public void disable() {
        enabled = false;
        running = false;
        raw.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        raw.setPower(0);
    }

    /** Resumes holding the target. */
    public void enable() {
        enabled = true;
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
        gains.send(raw);
        int ticks = (int) Math.round(target / unitsPerTick);
        if (!running || ticks != sentTicks) {
            raw.setVelocity(ticks);  // the SDK switches the motor to RUN_USING_ENCODER
            sentTicks = ticks;
            running = true;
        }
    }

    /** Settings for a {@link HubVelocityControl}; start from {@code motor.hubVelocityControl()}. */
    public static final class Builder {
        private final SmartMotor motor;
        private double unitsPerTick = 1;
        private double tolerance = Double.NaN;
        private DoubleSupplier p, i, d, f;

        Builder(SmartMotor motor) {
            this.motor = motor;
        }

        /**
         * Mechanism units per encoder tick, e.g. {@code Rev.coreHex().rpmPerTick()} for RPM.
         * Defaults to 1 (ticks per second).
         */
        public Builder unitsPerTick(double unitsPerTick) {
            if (unitsPerTick == 0 || !Double.isFinite(unitsPerTick)) {
                throw new IllegalArgumentException("unitsPerTick must be non-zero");
            }
            this.unitsPerTick = unitsPerTick;
            return this;
        }

        /**
         * Sets the maximum absolute speed error for {@link #isBusy()} to report that the target has been
         * reached. Required, in the same units as the target.
         * <p>
         * The speed reading moves in steps of {@link HubVelocityControl#getResolution()}, so a target can
         * sit half a step from the nearest reading. {@link #build()} throws if the tolerance is below half a
         * step. With a tolerance of one step or more, both readings next to the target count as reached, so
         * a speed that flickers between them stays within tolerance.
         */
        public Builder tolerance(double tolerance) {
            if (!(tolerance >= 0)) {
                throw new IllegalArgumentException("tolerance must be 0 or more");
            }
            this.tolerance = tolerance;
            return this;
        }

        /** The hub's speed-loop gains, in the hub's units. */
        public Builder kP(double kP) {
            return kP(() -> kP);
        }

        public Builder kP(DoubleSupplier kP) {
            this.p = kP;
            return this;
        }

        public Builder kI(double kI) {
            return kI(() -> kI);
        }

        public Builder kI(DoubleSupplier kI) {
            this.i = kI;
            return this;
        }

        public Builder kD(double kD) {
            return kD(() -> kD);
        }

        public Builder kD(DoubleSupplier kD) {
            this.d = kD;
            return this;
        }

        /** Roughly 32,767 divided by the motor's top speed in ticks/s. */
        public Builder kF(double kF) {
            return kF(() -> kF);
        }

        public Builder kF(DoubleSupplier kF) {
            this.f = kF;
            return this;
        }

        /**
         * @throws IllegalStateException if the tolerance is missing
         * @throws IllegalArgumentException if the tolerance is below half of
         * {@link HubVelocityControl#getResolution()}
         */
        public HubVelocityControl build() {
            if (Double.isNaN(tolerance)) {
                throw new IllegalStateException(
                        "HubVelocityControl needs a tolerance, so isBusy() knows when it's up to speed");
            }
            ControlResolution.checkTolerance("HubVelocityControl", "speed", tolerance,
                    ControlResolution.of(ControlResolution.MOTOR_VELOCITY_STEP, unitsPerTick));
            Hardware owner = Device.claimForControl(Collections.singletonList(motor));
            motor.useRawPower();
            HubVelocityControl control = new HubVelocityControl(this);
            if (owner != null) {
                owner.register(control);
            }
            return control;
        }
    }
}
