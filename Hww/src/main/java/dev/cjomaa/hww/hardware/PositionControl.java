package dev.cjomaa.hww.hardware;

import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.hardware.controllers.PID;
import dev.cjomaa.hww.hardware.controllers.PositionControlAlgorithm;
import dev.cjomaa.hww.hardware.controllers.TrapezoidProfile;

import java.util.List;
import java.util.Objects;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;
import java.util.function.LongSupplier;

/**
 * Controls position in mechanism units, such as inches or degrees, using sensor feedback.
 * {@code motor.positionControl()} creates the builder. Building the control reserves the motor and selects
 * {@code RUN_WITHOUT_ENCODER}. Motor direction affects both power and encoder readings.
 * <pre>{@code
 * PositionControl turret = hardware.motor("turret").positionControl()
 *         .unitsPerTick(Gearing.encoder(288).degreesPerTick())
 *         .controller(PID.builder().kP(0.01).kD(0.0004).kS(0.05).deadband(0.5).build())
 *         .travel(Travel.wrapped(-270, 270))
 *         .tolerance(1)
 *         .build();
 *
 * turret.setTarget(90);
 * if (!turret.isBusy()) { ... }
 * }</pre>
 * {@link Hardware} updates the control after commands in each init and active loop. The first
 * {@link #setTarget} can start motion during INIT. For manual operation, {@link #setManualPower} replaces
 * the target and {@link #holdCurrentPosition} holds the position measured when manual input ends.
 * <p>
 * {@link Builder#profile(double, double)} limits setpoint velocity and acceleration. {@link Builder#kV} and
 * {@link Builder#kA} add feedforward for the planned velocity and acceleration.
 * <p>
 * {@link Builder#absolute} initializes the position from a second sensor, such as a potentiometer or
 * {@link AnalogEncoder}. The primary sensor tracks subsequent motion. With a correction time constant, the
 * control also uses the absolute sensor to correct drift over time.
 * <pre>{@code
 * PositionControl arm = hub.motor(1).positionControl()
 *         .unitsPerTick(Melonbotics.encoder().stage(20, 60).degreesPerTick())         // quadrature -> arm
 *         .absolute(absolute, Gearing.encoder(360).stage(20, 60).degreesPerTick())    // absolute -> arm
 *         .startNear(45)                                                              // middle of travel
 *         ...
 * }</pre>
 */
public final class PositionControl implements Updatable {
    private final DoubleConsumer output;
    private final DoubleSupplier rawPosition;
    private final double unitsPerTick;
    private final double resolution;
    private final PositionControlAlgorithm controller;
    private final Travel travel;
    private final double tolerance;
    private final double maxVelocity, maxAcceleration;
    private final DoubleSupplier kV, kA;
    private final LongSupplier clock;
    private final double referenceVolts;
    private final DoubleSupplier batteryVolts;

    private double offset;
    private final FusedPosition fused;
    private boolean enabled = true;
    private boolean hasTarget;
    private double manualPower = Double.NaN;
    private double requested = Double.NaN;
    private double target;
    private TrapezoidProfile profile;
    private long profileStartNanos;
    private boolean profileClockStarted;
    private boolean profilePending;
    private double profileShift;
    private double power;

    private PositionControl(Builder builder) {
        this.output = builder.output;
        this.rawPosition = builder.rawPosition;
        this.unitsPerTick = builder.unitsPerTick;
        this.resolution = builder.resolution();
        this.controller = builder.controller;
        this.referenceVolts = builder.referenceVolts;
        this.batteryVolts = builder.batteryVolts;
        this.travel = builder.travel;
        this.tolerance = builder.tolerance;
        this.maxVelocity = builder.maxVelocity;
        this.maxAcceleration = builder.maxAcceleration;
        this.kV = builder.kV != null ? builder.kV : () -> 0;
        this.kA = builder.kA != null ? builder.kA : () -> 0;
        this.clock = builder.clock;
        if (builder.absolute == null) {
            this.fused = null;
        } else {
            DoubleSupplier raw = builder.rawPosition;
            double scale = builder.unitsPerTick;
            this.fused = new FusedPosition(() -> raw.getAsDouble() * scale, builder.absolute,
                    builder.absoluteTimeConstant, builder.clock).startNear(builder.startReference);
        }
    }

    /**
     * Sets a target in mechanism units. {@link Travel} maps the request to a reachable position. Repeating
     * the active request preserves the selected position and any running profile. After manual power, even
     * the previous target starts a new move.
     */
    public void setTarget(double target) {
        if (!Double.isFinite(target)) {
            throw new IllegalArgumentException("Target must be finite, got " + target);
        }
        if (hasTarget && target == requested) {
            return;
        }
        double position = getPosition();
        if (isManual()) {
            manualPower = Double.NaN;
            controller.reset();
        }
        this.requested = target;
        this.target = travel.chooseTarget(target, position, hasTarget ? this.target : Double.NaN);
        this.hasTarget = true;
        if (isProfiled()) {
            if (Double.isFinite(this.target) && isProfileRunning() && profile != null) {
                TrapezoidProfile.State start = currentSetpoint();
                startProfile(start.getPosition(), start.getVelocity());
            } else if (Double.isFinite(this.target) && Double.isFinite(position)) {
                startProfile(position, 0);
            } else {
                profile = null;
                profilePending = true;
            }
        } else {
            profile = null;
            profilePending = false;
        }
    }

    /** @return the position being driven to, after {@link Travel}, or NaN without a target (including manual). */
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
     * Replaces the target with direct power until the next target, hold or disable. Applied at
     * the end of each loop, limited to ±1, without PID, feedforward, profiling or voltage scaling.
     * At a clamped or wrapped limit, power can only move back in. Ignored while disabled.
     * To interrupt a scheduled move, schedule {@link #manualPower} instead.
     *
     * @throws IllegalArgumentException if the power is NaN or infinite
     */
    public void setManualPower(double power) {
        if (enabled) {
            manualPower = checkedManualPower(power);
            hasTarget = false;
            profile = null;
            profilePending = false;
        }
    }

    static double checkedManualPower(double power) {
        if (!Double.isFinite(power)) {
            throw new IllegalArgumentException("Manual power must be finite, got " + power);
        }
        return Math.max(-1, Math.min(1, power));
    }

    /** @return whether direct power is selected, including a request for zero power. */
    public boolean isManual() {
        return !Double.isNaN(manualPower);
    }

    /**
     * Holds this loop's measured position (limited to the travel range) without changing zero.
     * Drops any profile and starts the controller fresh. Call once when the driver lets go.
     *
     * @throws IllegalStateException if the reading is NaN or infinite, after cutting power
     */
    public void holdCurrentPosition() {
        double position = getPosition();
        if (!Double.isFinite(position)) {
            disable();
            throw new IllegalStateException("Can't hold position without a finite position reading");
        }
        holdAt(travel.limitPosition(position));
    }

    private void holdAt(double position) {
        manualPower = Double.NaN;
        controller.reset();
        profile = null;
        profilePending = false;
        requested = Double.NaN;
        target = position;
        hasTarget = true;
    }

    /**
     * Requires this control, reads power every loop and holds the position when the command ends.
     * Runs until interrupted, e.g. {@code arm.manualPower(() -> -gamepad2.leftStickY).until(...)}.
     */
    public Command manualPower(DoubleSupplier power) {
        return Command.build()
                .onUpdate(() -> setManualPower(power.getAsDouble()))
                .onEnd(interrupted -> {
                    if (isManual()) holdCurrentPosition();
                })
                .requires(this);
    }

    /** @return the current position, in mechanism units. */
    public double getPosition() {
        return fused != null ? fused.get() : rawPosition.getAsDouble() * unitsPerTick + offset;
    }

    /**
     * @return the smallest change in position this control can measure, in mechanism units: one encoder
     * tick, or one tick divided by the number of motors for an averaged {@link MotorGroup}. Returns NaN
     * for a supplied reading or ongoing absolute correction. Initial alignment alone keeps the encoder step.
     */
    public double getResolution() {
        return resolution;
    }

    /**
     * @return the absolute reading minus the estimated position before the last correction, in mechanism
     * units, or {@code NaN} without {@link Builder#absolute}. A difference that grows with travel can
     * indicate a scale mismatch. A sudden change can indicate slippage.
     */
    public double getAbsoluteDisagreement() {
        return fused != null ? fused.getDisagreement() : Double.NaN;
    }

    /**
     * @return the signed position error in mechanism units, or zero without a target. Continuous travel
     * applies its hysteresis margin when selecting an equivalent target.
     */
    public double getError() {
        return hasTarget ? travel.error(target, getPosition()) : 0;
    }

    /**
     * @return true while enabled with a target and either the profile is running or the absolute position
     * error exceeds tolerance. Manual mode clears the target.
     */
    public boolean isBusy() {
        if (!enabled || !hasTarget) {
            return false;
        }
        return isProfileRunning() || ControlResolution.outsideTolerance(getError(), tolerance, target);
    }

    /**
     * @return the current profile position, velocity, and acceleration. Without a profile, the setpoint is
     * the target with zero velocity and acceleration.
     */
    public TrapezoidProfile.State getSetpoint() {
        if (isProfiled() && profile != null) {
            return currentSetpoint();
        }
        return new TrapezoidProfile.State(getTarget(), 0, 0);
    }

    /** @return the power sent on the last update. */
    public double getPower() {
        return power;
    }

    public PositionControlAlgorithm getController() {
        return controller;
    }

    /**
     * Declares the current position to be {@code position}, e.g. 0 at a known starting point. If a
     * target or manual power was set, the mechanism holds here. Not available
     * with {@link Builder#absolute}, where the absolute sensor decides where zero is.
     */
    public void resetPosition(double position) {
        if (!Double.isFinite(position)) {
            throw new IllegalArgumentException("Position must be finite, got " + position);
        }
        if (fused != null) {
            throw new IllegalStateException(
                    "This control takes its position from its absolute sensor; calibrate that sensor's offset instead");
        }
        offset += position - getPosition();
        if (hasTarget || isManual()) {
            holdAt(position);
        } else {
            controller.reset();
        }
    }

    /** Cuts power immediately. Keeps a position target for {@link #enable()}, but drops manual power. */
    public void disable() {
        enabled = false;
        manualPower = Double.NaN;
        profile = null;
        profilePending = false;
        power = 0;
        output.accept(0);
    }

    /** Resumes position control from the current measurement if a target is set. */
    public void enable() {
        if (enabled) {
            return;
        }
        enabled = true;
        controller.reset();
        if (hasTarget && isProfiled()) {
            double position = getPosition();
            if (Double.isFinite(position) && Double.isFinite(target)) {
                startProfile(position, 0);
            } else {
                profile = null;
                profilePending = true;
            }
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    /** {@link Hardware} calls this once per loop; call it yourself only if the control wasn't built from Hardware. */
    @Override
    public void update() {
        if (isManual()) {
            power = travel.manualPower(manualPower, getPosition());
            output.accept(power);
            return;
        }
        if (!enabled || !hasTarget) {
            return;
        }
        double position = getPosition();
        if (!Double.isFinite(position)) {
            power = 0;
            output.accept(0);
            return;
        }
        if (!Double.isFinite(target)) {
            target = travel.chooseTarget(requested, position, Double.NaN);
            if (!Double.isFinite(target)) {
                power = 0;
                output.accept(0);
                return;
            }
            if (isProfiled()) {
                startProfile(position, 0);
            }
        }
        if (isProfiled() && profilePending) {
            startProfile(position, 0);
        }
        if (travel.isContinuous()) {
            // Re-pick the short way only if the mechanism ended up well over half a turn from the
            // target, and remember it, so sensor noise near half a turn can't flip the direction.
            double anchored = travel.reanchor(target, position);
            if (anchored != target) {
                if (isProfileRunning()) {
                    target = anchored;
                    startProfile(position, 0);
                } else {
                    profileShift += anchored - target;
                    target = anchored;
                }
            }
        }
        double aim = target;
        double feedforward = 0;
        if (isProfiled() && profile != null) {
            if (!profileClockStarted) {
                profileStartNanos = clock.getAsLong();
                profileClockStarted = true;
            }
            TrapezoidProfile.State setpoint = currentSetpoint();
            double limitedAim = travel.limitPosition(setpoint.getPosition());
            aim = limitedAim;
            if (limitedAim == setpoint.getPosition()) {
                feedforward = kV.getAsDouble() * setpoint.getVelocity()
                        + kA.getAsDouble() * setpoint.getAcceleration();
            }
        }
        power = BatteryMonitor.compensate(controller.calculate(aim, position) + feedforward,
                referenceVolts, referenceVolts > 0 ? batteryVolts.getAsDouble() : Double.NaN);
        output.accept(power);
    }

    private boolean isProfiled() {
        return maxVelocity > 0;
    }

    private boolean isProfileRunning() {
        return isProfiled() && (profilePending || (profile != null && !profile.isFinished(elapsedSeconds())));
    }

    private TrapezoidProfile.State currentSetpoint() {
        TrapezoidProfile.State state = profile.sample(elapsedSeconds());
        return profileShift == 0 ? state
                : new TrapezoidProfile.State(state.getPosition() + profileShift, state.getVelocity(),
                        state.getAcceleration());
    }

    private void startProfile(double startPosition, double startVelocity) {
        profile = new TrapezoidProfile(maxVelocity, maxAcceleration, startPosition, startVelocity, target);
        profileClockStarted = false;
        profilePending = false;
        profileShift = 0;
    }

    private double elapsedSeconds() {
        return profileClockStarted ? Math.max(0, (clock.getAsLong() - profileStartNanos) / 1e9) : 0;
    }

    /**
     * Resolves the battery voltage source before claiming the device. A missing source leaves the device
     * available for another control.
     */
    static DoubleSupplier batterySource(double referenceVolts, DoubleSupplier given, List<? extends Device> devices) {
        if (referenceVolts <= 0 || given != null) {
            return given;
        }
        Hardware owner = Device.ownerOf(devices);
        if (owner == null) {
            throw new IllegalStateException(
                    "referenceVoltage reads the battery through Hardware, so the device must come from hardware or a hub");
        }
        owner.getBatteryVoltage(); // starts the periodic reads
        return owner::getBatteryVoltage;
    }

    /** Settings for a {@link PositionControl}; start from {@code motor.positionControl()}. */
    public static final class Builder {
        private final List<? extends Device> devices;
        private final DoubleConsumer output;
        private final DoubleSupplier rawPosition;
        private final double sourceStep;
        private final Runnable prepare;
        private double unitsPerTick = 1;
        private PositionControlAlgorithm controller;
        private Travel travel = Travel.free();
        private double tolerance = Double.NaN;
        private double maxVelocity, maxAcceleration;
        private DoubleSupplier kV, kA;
        private LongSupplier clock = System::nanoTime;
        private double referenceVolts;
        private DoubleSupplier batteryVolts;
        private DoubleUnaryOperator absolute;
        private double absoluteTimeConstant = Double.POSITIVE_INFINITY;
        private double startReference;
        private boolean startNearSet;

        /**
         * @param sourceStep the smallest change {@code rawPosition} can show, or
         * {@link ControlResolution#UNKNOWN}
         */
        Builder(List<? extends Device> devices, DoubleConsumer output, DoubleSupplier rawPosition,
                double sourceStep, Runnable prepare) {
            this.devices = devices;
            this.output = output;
            this.rawPosition = rawPosition;
            this.sourceStep = sourceStep;
            this.prepare = prepare;
        }

        /**
         * Sets mechanism units per encoder tick or per unit of the position source. The default is 1.
         * {@link Gearing} computes the scale, for example
         * {@code Gearing.encoder(28).gearbox(19.2).stage(20, 60).degreesPerTick()}.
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

        /** The algorithm that turns target and position into power, e.g. a {@code PID}. Required. */
        public Builder controller(PositionControlAlgorithm controller) {
            this.controller = Objects.requireNonNull(controller, "controller");
            return this;
        }

        /** How the mechanism may move; see {@link Travel}. Defaults to {@link Travel#free()}. */
        public Builder travel(Travel travel) {
            this.travel = Objects.requireNonNull(travel, "travel");
            return this;
        }

        /**
         * Sets the maximum absolute position error for arrival, in mechanism units. Required.
         * {@link #isBusy()} also waits for the profile to finish.
         * <p>
         * When {@link PositionControl#getResolution()} is known, a target can sit half a step from the
         * nearest reading. {@link #build()} throws if the tolerance is below half a step.
         */
        public Builder tolerance(double tolerance) {
            if (!Double.isFinite(tolerance) || !(tolerance >= 0)) {
                throw new IllegalArgumentException("tolerance must be finite and 0 or more, not " + tolerance);
            }
            this.tolerance = tolerance;
            return this;
        }

        /**
         * Limits the profile to {@code maxVelocity} mechanism units per second and {@code maxAcceleration}
         * mechanism units per second squared.
         */
        public Builder profile(double maxVelocity, double maxAcceleration) {
            if (!Double.isFinite(maxVelocity) || !(maxVelocity > 0)
                    || !Double.isFinite(maxAcceleration) || !(maxAcceleration > 0)) {
                throw new IllegalArgumentException("maxVelocity and maxAcceleration must be positive and finite");
            }
            this.maxVelocity = maxVelocity;
            this.maxAcceleration = maxAcceleration;
            return this;
        }

        /** Power per unit/second of planned speed along the profile. Needs {@link #profile}. */
        public Builder kV(double kV) {
            return kV(() -> kV);
        }

        public Builder kV(DoubleSupplier kV) {
            this.kV = kV;
            return this;
        }

        /** Power per unit/second² of planned acceleration along the profile. Needs {@link #profile}. */
        public Builder kA(double kA) {
            return kA(() -> kA);
        }

        public Builder kA(DoubleSupplier kA) {
            this.kA = kA;
            return this;
        }

        /**
         * Initializes position from an absolute encoder. {@code unitsPerDegree} converts encoder degrees to
         * mechanism units, for example {@code Gearing.encoder(360).stage(20, 60).degreesPerTick()}. The
         * initial reading uses the equivalent angle nearest {@link #startNear}. Subsequent motion uses only
         * the primary sensor.
         */
        public Builder absolute(AnalogEncoder encoder, double unitsPerDegree) {
            return absolute(encoder, unitsPerDegree, Double.POSITIVE_INFINITY);
        }

        /**
         * Initializes position as in {@link #absolute(AnalogEncoder, double)} and corrects drift toward the
         * absolute reading over time. A shorter {@code timeConstantSeconds} corrects drift faster but passes
         * more sensor noise through. Typical values are 0.5 to 2 seconds.
         */
        public Builder absolute(AnalogEncoder encoder, double unitsPerDegree, double timeConstantSeconds) {
            Objects.requireNonNull(encoder, "encoder");
            requireScale(unitsPerDegree, "unitsPerDegree");
            this.absolute = estimate -> unitsPerDegree * encoder.getAngleNear(estimate / unitsPerDegree);
            return absoluteTimeConstant(timeConstantSeconds);
        }

        /**
         * Adds an absolute sensor that doesn't wrap, such as a potentiometer ({@code pot::getAngle}),
         * scaled into mechanism units by {@code unitsPerUnit}. Only the starting position comes from it.
         */
        public Builder absolute(DoubleSupplier source, double unitsPerUnit) {
            return absolute(source, unitsPerUnit, Double.POSITIVE_INFINITY);
        }

        /** Like {@link #absolute(DoubleSupplier, double)}, and keeps correcting over about {@code timeConstantSeconds}. */
        public Builder absolute(DoubleSupplier source, double unitsPerUnit, double timeConstantSeconds) {
            Objects.requireNonNull(source, "source");
            requireScale(unitsPerUnit, "unitsPerUnit");
            this.absolute = estimate -> unitsPerUnit * source.getAsDouble();
            return absoluteTimeConstant(timeConstantSeconds);
        }

        /**
         * Sets the reference position for resolving the first absolute encoder reading. The default is zero.
         * The true starting position must be within half an encoder turn of this reference in mechanism
         * units. With a 20-to-60 reduction, one encoder turn spans 120° of mechanism travel, so the
         * reference must be within 60°. Requires {@link #absolute}.
         */
        public Builder startNear(double reference) {
            this.startReference = reference;
            this.startNearSet = true;
            return this;
        }

        private Builder absoluteTimeConstant(double timeConstantSeconds) {
            if (!(timeConstantSeconds > 0)) {
                throw new IllegalArgumentException(
                        "timeConstantSeconds must be positive (Double.POSITIVE_INFINITY for the start only)");
            }
            this.absoluteTimeConstant = timeConstantSeconds;
            return this;
        }

        private double resolution() {
            // Ongoing correction can change the estimate by a fraction of a tick.
            return Double.isFinite(absoluteTimeConstant)
                    ? ControlResolution.UNKNOWN : ControlResolution.of(sourceStep, unitsPerTick);
        }

        private static void requireScale(double scale, String name) {
            if (scale == 0 || Double.isNaN(scale) || Double.isInfinite(scale)) {
                throw new IllegalArgumentException(name + " must be non-zero");
            }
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

        /** For tests: the clock used for profile timing. */
        Builder clock(LongSupplier clock) {
            this.clock = clock;
            return this;
        }

        /**
         * @throws IllegalStateException if a required setting is missing or two settings don't go together
         * @throws IllegalArgumentException if the tolerance is below half of
         * {@link PositionControl#getResolution()}
         */
        public PositionControl build() {
            if (controller == null) {
                throw new IllegalStateException(
                        "PositionControl needs a controller, e.g. .controller(PID.builder()...build())");
            }
            if (controller instanceof PID && ((PID) controller).isContinuous()) {
                throw new IllegalStateException(
                        "PositionControl handles wrapping through Travel.continuous() or Travel.wrapped(...); "
                                + "remove .continuous() from PID.");
            }
            if (Double.isNaN(tolerance)) {
                throw new IllegalStateException(
                        "PositionControl needs a tolerance, so isBusy() knows when it has arrived");
            }
            if ((kV != null || kA != null) && maxVelocity <= 0) {
                throw new IllegalStateException(
                        "kV and kA only apply with a profile; add .profile(maxVelocity, maxAcceleration)");
            }
            if (startNearSet && absolute == null) {
                throw new IllegalStateException("startNear only applies with an absolute sensor; add .absolute(...)");
            }
            ControlResolution.checkTolerance("PositionControl", "position", tolerance, resolution());
            batteryVolts = batterySource(referenceVolts, batteryVolts, devices);
            Hardware owner = Device.claimForControl(devices);
            prepare.run();
            PositionControl control = new PositionControl(this);
            if (owner != null) {
                owner.register(control);
            }
            return control;
        }
    }
}
