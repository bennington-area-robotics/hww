package dev.cjomaa.hww.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import dev.cjomaa.hww.commands.Command;

import java.util.Collections;
import java.util.function.DoubleSupplier;

/**
 * Holds a single motor at a position in mechanism units using the hub's
 * {@code RUN_TO_POSITION} loop. The example lift measures height in inches from the motor's zero.
 * <pre>{@code
 * HubPositionControl lift = hardware.motor("lift").hubPositionControl()
 *         .unitsPerTick(GoBilda.yellowJacket(312).spool(38, DistanceUnit.MM).inchesPerTick())
 *         .tolerance(0.25)
 *         .maxPower(0.8)
 *         .build();
 * }</pre>
 * Call {@code lift.setTarget(12)} to set the goal and continue immediately. In a command
 * sequence, use {@code lift.moveTo(12)} to wait until the lift is within 0.25 inches of the target.
 * The hub continues holding the target after the command finishes. For manual operation use
 * {@link #setManualPower}, then {@link #holdCurrentPosition} when the driver lets go.
 * <p>
 * Building this control claims the motor. The first target starts the hub loop, which continues
 * between opmode updates. {@link #isBusy()} checks the current reading against the target using
 * the configured tolerance. Use {@link PositionControl} for motion profiles, feedforward, absolute
 * sensors, wrapping travel, or a group of motors.
 */
public final class HubPositionControl implements Updatable {
    private final SmartMotor motor;
    private final DcMotorEx raw;
    private final double unitsPerTick;
    private final double tolerance;
    private final HubGains gains;
    private double maxPower;

    private double offset;
    private boolean enabled = true;
    private boolean hasTarget;
    private double manualPower = Double.NaN;
    private double target;
    private boolean running;
    private int sentTarget;
    private double sentPower = Double.NaN;

    private HubPositionControl(Builder builder) {
        this.motor = builder.motor;
        this.raw = builder.motor.getRaw();
        this.unitsPerTick = builder.unitsPerTick;
        this.tolerance = builder.tolerance;
        this.maxPower = builder.maxPower;
        this.gains = new HubGains(motor.getName(), builder.positionP,
                builder.velocityP, builder.velocityI, builder.velocityD, builder.velocityF);
    }

    /** Sets the position to move to and hold, in mechanism units. Ends manual operation. */
    public void setTarget(double target) {
        if (!Double.isFinite(target)) {
            throw new IllegalArgumentException(motor.getName() + ": target must be a number, not " + target);
        }
        manualPower = Double.NaN;
        this.target = target;
        this.hasTarget = true;
    }

    /** @return the position being held, or NaN without a target (including manual). */
    public double getTarget() {
        return hasTarget ? target : Double.NaN;
    }

    /**
     * @return a command that requires this control, sets the target at start, and finishes when manual mode
     * is off and {@link #isBusy()} is false. Canceling the command leaves the target in effect. Direct
     * manual power suspends the wait. Scheduling {@link #manualPower} interrupts the move by default.
     */
    public Command moveTo(double target) {
        return Command.build()
                .onStart(() -> setTarget(target))
                .doneWhen(() -> !isManual() && !isBusy())
                .requires(this);
    }

    /**
     * Replaces the target with direct power in RUN_WITHOUT_ENCODER, limited by {@link #getMaxPower}.
     * Applied at the end of the loop until the next target, hold or disable. Ignored while disabled.
     * To interrupt a scheduled move, schedule {@link #manualPower} instead.
     *
     * @throws IllegalArgumentException if the power is NaN or infinite
     */
    public void setManualPower(double power) {
        if (enabled) {
            manualPower = PositionControl.checkedManualPower(power);
            hasTarget = false;
        }
    }

    /** @return whether direct power is selected, including a request for zero power. */
    public boolean isManual() {
        return !Double.isNaN(manualPower);
    }

    /** Holds this loop's measured position without changing zero. Call once when the driver lets go. */
    public void holdCurrentPosition() {
        setTarget(getPosition());
    }

    /** Requires this control, reads power every loop and holds the position when the command ends. */
    public Command manualPower(DoubleSupplier power) {
        return Command.build()
                .onUpdate(() -> setManualPower(power.getAsDouble()))
                .onEnd(interrupted -> {
                    if (isManual()) holdCurrentPosition();
                })
                .requires(this);
    }

    /** @return this loop's position, in mechanism units. */
    public double getPosition() {
        return motor.getPosition() * unitsPerTick + offset;
    }

    /** @return the smallest change in position this control can measure, in mechanism units: one encoder tick. */
    public double getResolution() {
        return ControlResolution.of(ControlResolution.MOTOR_POSITION_STEP, unitsPerTick);
    }

    /** @return the target minus the position, or NaN without a target. */
    public double getError() {
        return hasTarget ? target - getPosition() : Double.NaN;
    }

    /** @return true until within tolerance of the target. False when disabled, manual or without a target. */
    public boolean isBusy() {
        return enabled && hasTarget && ControlResolution.outsideTolerance(getError(), tolerance, target);
    }

    /** Caps both manual and position power, from 0 (exclusive) to 1. */
    public void setMaxPower(double maxPower) {
        this.maxPower = Builder.checkMaxPower(maxPower);
    }

    public double getMaxPower() {
        return maxPower;
    }

    /**
     * Declares the current position to be {@code position}, e.g. 0 at a known starting point. If a
     * target or manual power was set, the mechanism holds here.
     */
    public void resetPosition(double position) {
        if (!Double.isFinite(position)) {
            throw new IllegalArgumentException(motor.getName() + ": position must be a number, not " + position);
        }
        offset += position - getPosition();
        if (hasTarget || isManual()) {
            setTarget(position);
        }
    }

    /** Cuts power immediately. Keeps a position target for {@link #enable()}, but drops manual power. */
    public void disable() {
        enabled = false;
        manualPower = Double.NaN;
        useRawPower(0);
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
        if (isManual()) {
            useRawPower(Math.max(-maxPower, Math.min(maxPower, manualPower)));
            return;
        }
        if (!enabled || !hasTarget) {
            return;
        }
        if (!running && !Double.isNaN(sentPower)) {
            sendPower(0);   // don't carry signed manual power into RUN_TO_POSITION
        }
        gains.send(raw);
        int sdkTarget = motor.toSdkTarget(targetTicks());
        if (!running || sdkTarget != sentTarget) {
            raw.setTargetPosition(sdkTarget);
            sentTarget = sdkTarget;
        }
        if (!running) {
            raw.setTargetPositionTolerance(toleranceTicks());
            raw.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            running = true;
        }
        sendPower(maxPower);
    }

    private void useRawPower(double power) {
        if (running) {
            // The SDK re-applies the last power when it changes modes.
            sendPower(0);
            motor.useRawPower();
            running = false;
        }
        sendPower(power);
    }

    private void sendPower(double power) {
        if (power != sentPower) {
            raw.setPower(power);
            sentPower = power;
        }
    }

    /** After the hub's count is reset, sends the target in the new count and re-applies power on the next update. */
    void onHubReset() {
        sentPower = Double.NaN;
        if (running && hasTarget) {
            sentTarget = motor.toSdkTarget(targetTicks());
            raw.setTargetPosition(sentTarget);
        }
    }

    private int targetTicks() {
        long ticks = Math.round((target - offset) / unitsPerTick);
        return (int) Math.max(Integer.MIN_VALUE, Math.min(Integer.MAX_VALUE, ticks));
    }

    private int toleranceTicks() {
        long ticks = (long) Math.floor(tolerance / Math.abs(unitsPerTick));
        return (int) Math.max(0, Math.min(65535, ticks));
    }

    /** Settings for a {@link HubPositionControl}; start from {@code motor.hubPositionControl()}. */
    public static final class Builder {
        private final SmartMotor motor;
        private double unitsPerTick = 1;
        private double tolerance = Double.NaN;
        private double maxPower = 1;
        private DoubleSupplier positionP, velocityP, velocityI, velocityD, velocityF;

        Builder(SmartMotor motor) {
            this.motor = motor;
        }

        /**
         * Mechanism units per encoder tick. Work it out with {@link Gearing}, e.g.
         * {@code GoBilda.yellowJacket(312).degreesPerTick()}. Defaults to 1 (ticks).
         */
        public Builder unitsPerTick(double unitsPerTick) {
            if (!Double.isFinite(unitsPerTick) || !(unitsPerTick > 0)) {
                throw new IllegalArgumentException(
                        "unitsPerTick must be positive and finite, not " + unitsPerTick
                                + ". Reverse the motor direction instead.");
            }
            this.unitsPerTick = unitsPerTick;
            return this;
        }

        /**
         * Sets the position tolerance in mechanism units for both {@link #isBusy()} and the hub's position
         * loop. Required.
         * <p>
         * The position reading moves in steps of one encoder tick ({@link HubPositionControl#getResolution()}),
         * so a target can sit half a tick from the nearest reading. {@link #build()} throws if the tolerance
         * is below half a tick.
         */
        public Builder tolerance(double tolerance) {
            if (!Double.isFinite(tolerance) || !(tolerance >= 0)) {
                throw new IllegalArgumentException("tolerance must be finite and 0 or more, not " + tolerance);
            }
            this.tolerance = tolerance;
            return this;
        }

        /** Caps the power the hub uses, from 0 (exclusive) to 1. Defaults to 1. */
        public Builder maxPower(double maxPower) {
            this.maxPower = checkMaxPower(maxPower);
            return this;
        }

        /**
         * Sets the hub's position-loop P gain, which converts encoder error in ticks to a speed goal.
         * The hub uses raw ticks even when targets are in mechanism units. Omitted gains keep the
         * SDK's defaults for the configured motor type.
         */
        public Builder positionKP(double kP) {
            return positionKP(() -> kP);
        }

        public Builder positionKP(DoubleSupplier kP) {
            this.positionP = kP;
            return this;
        }

        /**
         * Sets the P gain of the hub velocity loop that tracks the position loop's speed goal.
         * The I, D and F setters configure the same loop. Each gain accepts a fixed value or a
         * {@link DoubleSupplier} for live tuning. Changes are sent on the next control update.
         */
        public Builder velocityKP(double kP) {
            return velocityKP(() -> kP);
        }

        public Builder velocityKP(DoubleSupplier kP) {
            this.velocityP = kP;
            return this;
        }

        public Builder velocityKI(double kI) {
            return velocityKI(() -> kI);
        }

        public Builder velocityKI(DoubleSupplier kI) {
            this.velocityI = kI;
            return this;
        }

        public Builder velocityKD(double kD) {
            return velocityKD(() -> kD);
        }

        public Builder velocityKD(DoubleSupplier kD) {
            this.velocityD = kD;
            return this;
        }

        public Builder velocityKF(double kF) {
            return velocityKF(() -> kF);
        }

        public Builder velocityKF(DoubleSupplier kF) {
            this.velocityF = kF;
            return this;
        }

        /**
         * @throws IllegalStateException if the tolerance is missing
         * @throws IllegalArgumentException if the tolerance is below half of
         * {@link HubPositionControl#getResolution()}
         */
        public HubPositionControl build() {
            if (Double.isNaN(tolerance)) {
                throw new IllegalStateException(
                        "HubPositionControl needs a tolerance, so isBusy() knows when it's there");
            }
            ControlResolution.checkTolerance("HubPositionControl", "position", tolerance,
                    ControlResolution.of(ControlResolution.MOTOR_POSITION_STEP, unitsPerTick));
            Hardware owner = Device.claimForControl(Collections.singletonList(motor));
            motor.useRawPower();
            HubPositionControl control = new HubPositionControl(this);
            control.gains.prefetch(control.raw);
            motor.setOnHubReset(control::onHubReset);
            if (owner != null) {
                owner.register(control);
            }
            return control;
        }

        static double checkMaxPower(double maxPower) {
            if (!(maxPower > 0 && maxPower <= 1)) {
                throw new IllegalArgumentException("maxPower must be above 0 and at most 1, not " + maxPower);
            }
            return maxPower;
        }
    }
}
