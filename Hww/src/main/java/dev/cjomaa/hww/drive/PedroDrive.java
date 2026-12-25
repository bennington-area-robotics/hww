package dev.cjomaa.hww.drive;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import dev.cjomaa.hww.commands.Command;
import dev.cjomaa.hww.core.Field;
import dev.cjomaa.hww.core.Hww;
import dev.cjomaa.hww.utilities.Pose;

import java.util.Collections;
import java.util.Objects;
import java.util.Set;
import java.util.function.DoubleSupplier;
import java.util.function.UnaryOperator;

/**
 * Creates Pedro Pathing 3 drive commands using HWW poses, composed directly with {@link Hww} and
 * {@link Field} (no {@code PedroRobot} inheritance required).
 * <pre>{@code
 * PedroDrive drive = new PedroDrive(hww, Constants.create(hww.hardware.getHardwareMap()), field);
 * // follower.update() runs automatically inside hww.beginLoop().
 * }</pre>
 */
public final class PedroDrive {
    /** Maximum interval between {@link #turnPowerTo} calculations before the heading controllers reset. */
    static final double RESTART_AFTER_SECONDS = 0.1;

    /** The Pedro follower, updated automatically each loop via {@link Hww#onLoop(Runnable)}. */
    public final Follower follower;
    private final Field field;
    private long lastTurnPowerNanos;

    /**
     * Composes a Pedro follower with {@code hww} (registering {@code follower::update} on every
     * {@link Hww#beginLoop()}) and {@code field} (for alliance symmetry and driver heading).
     */
    public PedroDrive(Hww hww, Follower follower, Field field) {
        this(follower, field);
        Objects.requireNonNull(hww, "hww").onLoop(this.follower::update);
    }

    /** Constructs a {@code PedroDrive} without registering an automatic loop updater. */
    public PedroDrive(Follower follower, Field field) {
        this.follower = Objects.requireNonNull(follower, "follower");
        this.field = Objects.requireNonNull(field, "field");
    }

    /** @return the follower's current field pose in inches and degrees. */
    public Pose getPose() {
        return Pose.fromPedro(follower.pose());
    }

    /** Sets the follower's pose estimate from an HWW pose in inches and degrees. */
    public void setPose(Pose pose) {
        follower.setPose(Objects.requireNonNull(pose, "pose").toPedro());
    }

    /** @return a straight path from the pose at command start to {@code end}. See {@link DrivePath#lineTo}. */
    public DrivePath lineTo(Pose end) {
        return start().lineTo(end);
    }

    /** @return a Bézier path from the pose at command start to {@code end}. See {@link DrivePath#curveTo}. */
    public DrivePath curveTo(Pose end, Pose control, Pose... moreControls) {
        return start().curveTo(end, control, moreControls);
    }

    /** @return a path in one smooth curve through the given points; see {@link DrivePath#curveThrough}. */
    public DrivePath curveThrough(Pose first, Pose second, Pose... more) {
        return start().curveThrough(first, second, more);
    }

    /**
     * Returns a path builder for red-alliance coordinates. On blue, the builder applies the robot's field
     * symmetry to each waypoint, control point, and facing point as it is added. The starting pose always
     * comes directly from the follower when the command starts.
     */
    public DrivePath.Start fromRed() {
        return start().fromRed();
    }

    /** Returns a path builder that maps blue-alliance coordinates to red on red runs. See {@link #fromRed()}. */
    public DrivePath.Start fromBlue() {
        return start().fromBlue();
    }

    /**
     * Returns a path builder with a speed limit in inches per second for all segments. A segment's own limit
     * takes precedence. The limit applies only to this path and requires Pedro's Foresight algorithm.
     */
    public DrivePath.Start maxSpeed(double inchesPerSecond) {
        return start().maxSpeed(inchesPerSecond);
    }

    /**
     * Holds the current position and turns to field heading {@code headingDegrees} by the shortest
     * route. The command finishes within {@value TurnInPlace#TOLERANCE_DEGREES}° of the target
     * when the angular speed falls below {@value TurnInPlace#STOPPED_DEGREES_PER_SECOND}°/s.
     * It also finishes if the speed stays below that threshold for {@value TurnInPlace#STALL_SECONDS} s
     * outside tolerance. The follower keeps holding the target after completion. Interrupting the
     * command holds the pose reached at interruption.
     */
    public Command turnTo(double headingDegrees) {
        return start().turnTo(headingDegrees);
    }

    // ---------------------------------------------------------------------------------------------
    // Teleop

    /**
     * Returns a manual drive command relative to the driver's station. Positive inputs drive away from the
     * driver, strafe to the driver's left, and turn counterclockwise. {@link TeleOpDrive} reads each input
     * every loop in the range -1 to 1. Field-centric driving requires an accurate heading estimate. Set a
     * start pose or use {@link #resetHeading()} when the robot faces away from the driver.
     */
    public TeleOpDrive fieldCentric(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise) {
        return new TeleOpDrive(this, forward, left, counterClockwise, true, field.driverHeading());
    }

    /**
     * Returns a manual drive command relative to the robot. Positive inputs drive forward, strafe to the
     * robot's left, and turn counterclockwise. Input ranges match {@link #fieldCentric}.
     */
    public TeleOpDrive robotCentric(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier counterClockwise) {
        return new TeleOpDrive(this, forward, left, counterClockwise, false, 0);
    }

    /**
     * Computes turn power from -1 to 1 toward the field heading {@code headingDegrees}. Positive power turns
     * counterclockwise. Foresight predicts the heading after braking, then applies heading feedback and
     * static feedforward. A teleop can use this as the turn input to {@link #fieldCentric} or
     * {@link #robotCentric}.
     * <pre>{@code
     * () -> gamepad1.rightBumper ? robot.drive.turnPowerTo(90) : -gamepad1.rightStickX
     * }</pre>
     * Returns zero while the follower tracks a path or holds a pose because both operations use the same
     * controllers. The controllers reset after a gap longer than {@value #RESTART_AFTER_SECONDS} seconds
     * between calculations.
     * @throws IllegalStateException if the follower does not use Foresight
     */
    public double turnPowerTo(double headingDegrees) {
        ForesightConfig config = foresight("turnPowerTo").config;
        if (follower.following() || follower.holding()) {
            return 0;
        }
        long now = System.nanoTime();
        if ((now - lastTurnPowerNanos) / 1e9 > RESTART_AFTER_SECONDS) {
            config.headingFeedback.get().reset();
            config.headingStaticFF.get().reset();
        }
        lastTurnPowerNanos = now;
        // As Foresight's hold does: correct toward where the heading will settle if braked now.
        double omega = follower.twist().omega;
        Vector2D brake = config.headingBrakeCoefficients.get();
        double settled = follower.pose().heading() + omega * Math.abs(omega) * brake.y() + omega * brake.x();
        double error = Angle.normalizeSigned(Math.toRadians(headingDegrees) - settled);
        double power = config.headingFeedback.get().calculate(0, error)
                + config.headingStaticFF.get().calculate(0, Angle.turnDirection(error));
        return Math.max(-1, Math.min(1, power));
    }

    /**
     * Computes turn power toward the X and Y coordinates of {@code point} using {@link #turnPowerTo}.
     * Ignores the point's heading and returns zero at distances under half an inch.
     */
    public double turnPowerToward(Pose point) {
        Pose here = Pose.fromPedro(follower.pose());
        return here.distanceTo2D(point) < DrivePath.MIN_SEGMENT_INCHES ? 0 : turnPowerTo(here.angleTo(point));
    }

    /**
     * Sets the follower's heading estimate to the alliance's forward direction, preserving X and Y. For
     * field-centric driving, call this when the robot faces directly away from the driver.
     */
    public void resetHeading() {
        follower.setHeading(Math.toRadians(field.driverHeading()));
    }

    /**
     * Returns a command that follows a Pedro path with a configured heading rule, such as
     * {@code .linear(..)} or {@code .tangent()}. The command ends when the follower clears its busy flag.
     * Interruption holds the current pose.
     */
    public Command follow(Path path) {
        Objects.requireNonNull(path, "path");
        return Command.build()
                .onStart(() -> follower.follow(path))
                .doneWhen(() -> !follower.isBusy())
                .onEnd(this::holdIfInterrupted)
                .requires(this);
    }

    private DrivePath.Start start() {
        return new DrivePath.Start(this);
    }

    /**
     * @return the follower's Foresight algorithm
     * @throws IllegalStateException if {@code feature} requires Foresight and the follower uses another
     * algorithm
     */
    Foresight foresight(String feature) {
        if (!(follower.algorithm() instanceof Foresight)) {
            throw new IllegalStateException(feature + " needs Pedro's Foresight algorithm, but this follower uses "
                    + follower.algorithm().getClass().getSimpleName() + ".");
        }
        return (Foresight) follower.algorithm();
    }

    UnaryOperator<Pose> fromRedMapping() {
        return field::fromRed;
    }

    UnaryOperator<Pose> fromBlueMapping() {
        return field::fromBlue;
    }

    Set<Object> requirement() {
        return Collections.singleton(this);
    }

    void holdIfInterrupted(boolean interrupted) {
        if (interrupted) {
            follower.hold(follower.pose());
        }
    }
}
